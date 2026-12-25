#ifndef ESP32
  #error This code runs on ESP32
#endif

#include <WiFi.h>
#include "robot_config.h"
#include "util.h"
#include "motors.h"
#include "lidar.h"
#include "ros.h"
#include "mq2.h"

CONFIG cfg;

float odom_pos_x   = 0.0f;
float odom_pos_y   = 0.0f;
float odom_pos_yaw = 0.0f;
float joint_prev_pos_left  = 0.0f;
float joint_prev_pos_right = 0.0f;

unsigned long telem_prev_pub_time_us = 0;
unsigned long sync_prev_time_us      = 0;
unsigned long ping_prev_time_us      = 0;
unsigned long last_cmd_vel_ms        = 0;
uint8_t       ping_fail_count        = 0;

unsigned long ramp_duration_us       = 0;
unsigned long ramp_start_time_us     = 0;
float ramp_start_rpm_right           = 0.0f;
float ramp_start_rpm_left            = 0.0f;
float ramp_target_rpm_right          = 0.0f;
float ramp_target_rpm_left           = 0.0f;
bool  ramp_enabled                   = true;

// Quản lý gửi 4 chunk LiDAR xen kẽ + khóa đơn điệu timestamp
float scan_transfer_buf[CONFIG::LIDAR_TOTAL_BINS];
float scan_transfer_period_s = 0.15f;
bool  tx_scan_active         = false;
uint8_t tx_chunk_idx         = 0;
unsigned long last_chunk_tx_us = 0;
builtin_interfaces__msg__Time scan_pub_stamp = {0, 0};

int64_t  first_tf_stamp_ms  = 0;
int64_t  last_tf_stamp_ms   = 0;
int64_t  last_scan_stamp_ms = 0;
uint32_t tf_published_count = 0;

void resetSessionTimingState() {
  tx_scan_active     = false;
  tx_chunk_idx       = 0;
  last_chunk_tx_us   = 0;
  first_tf_stamp_ms  = 0;
  last_tf_stamp_ms   = 0;
  last_scan_stamp_ms = 0;
  tf_published_count = 0;
  sync_prev_time_us  = 0;
  ping_prev_time_us  = 0;
  ping_fail_count    = 0;
}

void updateSpeedRamp() {
  if (ramp_target_rpm_right == motorRight.getTargetRPM() &&
      ramp_target_rpm_left  == motorLeft.getTargetRPM()) {
    return;
  }

  unsigned long time_now_us = esp_timer_get_time();
  unsigned long ramp_elapsed_time_us = time_now_us - ramp_start_time_us;

  float rpm_right, rpm_left;
  if (ramp_elapsed_time_us < ramp_duration_us) {
    float ratio = (float)ramp_elapsed_time_us / (float)ramp_duration_us;
    rpm_right = ramp_start_rpm_right + (ramp_target_rpm_right - ramp_start_rpm_right) * ratio;
    rpm_left  = ramp_start_rpm_left  + (ramp_target_rpm_left  - ramp_start_rpm_left)  * ratio;
  } else {
    rpm_right = ramp_target_rpm_right;
    rpm_left  = ramp_target_rpm_left;
  }

  setMotorSpeeds(rpm_left, rpm_right);
}

void setRampTarget(float target_rpm_left, float target_rpm_right) {
  ramp_target_rpm_left  = target_rpm_left;
  ramp_target_rpm_right = target_rpm_right;

  if (!ramp_enabled) {
    setMotorSpeeds(ramp_target_rpm_left, ramp_target_rpm_right);
    return;
  }

  ramp_start_rpm_left  = motorLeft.getTargetRPM();
  ramp_start_rpm_right = motorRight.getTargetRPM();

  float diff_r = abs(cfg.rpm_to_speed(ramp_target_rpm_right) - cfg.rpm_to_speed(ramp_start_rpm_right));
  float diff_l = abs(cfg.rpm_to_speed(ramp_target_rpm_left)  - cfg.rpm_to_speed(ramp_start_rpm_left));
  float max_diff = max(diff_r, diff_l);

  ramp_duration_us   = (unsigned long)(max_diff * cfg.speed_diff_to_us);
  ramp_start_time_us = esp_timer_get_time();
  updateSpeedRamp();
}

void twist_sub_callback(const void *msgin) {
  const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;
  ping_fail_count = 0;

  // Khi báo cháy (đã hết 20s làm nóng): 
  if (!mq2_is_warming_up() && mq2_is_alarm()) {
    ramp_target_rpm_left  = 0.0f;
    ramp_target_rpm_right = 0.0f;
    setMotorSpeeds(0.0f, 0.0f);
    return;
  }

  last_cmd_vel_ms = millis();

  float twist_target_speed_right = 0.0f;
  float twist_target_speed_left  = 0.0f;
  cfg.twistToWheelSpeeds((float)msg->linear.x, (float)msg->angular.z,
    &twist_target_speed_right, &twist_target_speed_left);

  float twist_target_rpm_right = cfg.speed_to_rpm(twist_target_speed_right);
  float twist_target_rpm_left  = cfg.speed_to_rpm(twist_target_speed_left);

  float limited_target_rpm_right = absMin(twist_target_rpm_right, motorRight.getMaxRPM());
  float limited_target_rpm_left  = absMin(twist_target_rpm_left,  motorLeft.getMaxRPM());

  float final_l, final_r;
  if (twist_target_rpm_right != limited_target_rpm_right ||
      twist_target_rpm_left  != limited_target_rpm_left) {
    float scale_r = (twist_target_rpm_right != 0) ? (limited_target_rpm_right / twist_target_rpm_right) : 1.0f;
    float scale_l = (twist_target_rpm_left  != 0) ? (limited_target_rpm_left  / twist_target_rpm_left)  * 1.0f : 1.0f;
    float scale   = min(scale_r, scale_l);
    final_r = twist_target_rpm_right * scale;
    final_l = twist_target_rpm_left  * scale;
  } else {
    final_r = twist_target_rpm_right;
    final_l = twist_target_rpm_left;
  }

  setRampTarget(final_l, final_r);
}

void calcOdometry(float delta_angle_left, float delta_angle_right) {
  float distance_left  = delta_angle_left  * cfg.wheel_radius;
  float distance_right = delta_angle_right * cfg.wheel_radius;

  float average_distance = (distance_right + distance_left) * 0.5f;
  float d_yaw = (distance_right - distance_left) * cfg.base_wheel_track_recip;

  float average_angle = d_yaw * 0.5f + odom_pos_yaw;
  odom_pos_x   += cos(average_angle) * average_distance;
  odom_pos_y   += sin(average_angle) * average_distance;
  odom_pos_yaw  = atan2(sin(odom_pos_yaw + d_yaw), cos(odom_pos_yaw + d_yaw));
}

void spinTelem() {
  static int telem_pub_count = 0;
  unsigned long time_now_us  = esp_timer_get_time();
  if (time_now_us - telem_prev_pub_time_us < cfg.UROS_TELEM_PUB_PERIOD_US) return;
  telem_prev_pub_time_us = time_now_us;

  // Luôn tích lũy odometry cục bộ dù có tạm mất mạng hay bỏ qua nhịp do sync giờ
  float cur_angle_left  = motorLeft.getShaftAngle();
  float cur_angle_right = motorRight.getShaftAngle();
  calcOdometry(cur_angle_left - joint_prev_pos_left, cur_angle_right - joint_prev_pos_right);
  joint_prev_pos_left  = cur_angle_left;
  joint_prev_pos_right = cur_angle_right;

  if (agent_state == AGENT_CONNECTED && isTimeSynced()) {
    int64_t stamp_ms = rmw_uros_epoch_millis();
    if (stamp_ms > 1577836800000LL && stamp_ms < 2147000000000LL) {
      bool allow_publish = true;
      if (last_tf_stamp_ms > 0 && stamp_ms <= last_tf_stamp_ms) {
        if ((last_tf_stamp_ms - stamp_ms) > 2000LL) {
          // Đồng hồ nhảy lùi > 2s (Agent restart / NTP jump) -> reset toàn bộ mốc thời gian
          resetSessionTimingState();
        } else {
          // Nhảy lùi nhỏ vài ms do sync -> bỏ qua nhịp này tránh TF_OLD_DATA
          allow_publish = false;
        }
      }

      if (allow_publish) {
        float v_l = cfg.rpm_to_speed(motorLeft.getCurrentRPM());
        float v_r = cfg.rpm_to_speed(motorRight.getCurrentRPM());
        float odom_vel_x   = 0.5f * (v_r + v_l);
        float odom_vel_yaw = (v_r - v_l) * cfg.base_wheel_track_recip;

        if (publishOdometryAndVel(odom_pos_x, odom_pos_y, odom_pos_yaw,
                                  odom_vel_x, odom_vel_yaw, makeRosStampFromMs(stamp_ms))) {
          last_tf_stamp_ms = stamp_ms;
          if (first_tf_stamp_ms == 0) first_tf_stamp_ms = stamp_ms;
          if (tf_published_count < 1000) tf_published_count++;
        }
      }
    }
  }

  if (++telem_pub_count % cfg.SPIN_TELEM_STATS == 0) {
    uint32_t s_err = getAndResetScanPubFails();
    uint32_t t_err = getAndResetTfPubFails();
    String s = "LiDAR Hz ";
    s += String(lidar->getCurrentScanFreqHz(), 1);
    s += ", wheels RPM ";
    s += String(motorLeft.getCurrentRPM(), 1) + " / " + String(motorRight.getCurrentRPM(), 1);
    s += ", RSSI " + String(WiFi.RSSI()) + " dBm";
    s += ", synced=" + String(isTimeSynced() ? 1 : 0);
    s += ", MQ2=" + String(mq2_get_avg()) + "(L" + String(mq2_get_level()) + ")";
    if (s_err > 0 || t_err > 0) {
      s += ", pubErr=" + String(s_err) + "/" + String(t_err);
    }
    printlnNB(s);
  }
}

void spinPing() {
  if (agent_state != AGENT_CONNECTED) return;

  unsigned long time_now_us = esp_timer_get_time();

  // Đồng bộ giờ định kỳ (chưa sync được thì thử lại mỗi 2s)
  unsigned long sync_period = isTimeSynced() ? cfg.UROS_TIME_SYNC_PERIOD_US : cfg.UROS_TIME_SYNC_RETRY_US;
  if (sync_prev_time_us == 0 || (time_now_us - sync_prev_time_us >= sync_period)) {
    sync_prev_time_us = time_now_us;
    syncRosTime();
  }

  // Phát hiện khi Agent trên Ubuntu bị tắt/khởi động lại
  if (time_now_us - ping_prev_time_us >= cfg.UROS_PING_PUB_PERIOD_US) {
    ping_prev_time_us = time_now_us;
    if (pingAgent()) {
      ping_fail_count = 0;
    } else if (++ping_fail_count >= 3) {
      ping_fail_count = 0;
      agent_state = AGENT_DISCONNECTED;
    }
  }
}

void setup() {
  Serial.begin(cfg.MONITOR_BAUD);
  delay(300);

  Serial.print("ESP-IDF version ");
  Serial.println(esp_get_idf_version());
  Serial.print("Reset reason: ");
  Serial.println(reset_reason_to_string(esp_reset_reason()));

  setupLIDAR();
  setupMotors();
  setupMicroROS(&twist_sub_callback);
  mq2_setup();
}

void loop() {
  static bool was_timed_out     = false;
  static bool was_ros_connected = false;
  bool wifi_ok = (WiFi.status() == WL_CONNECTED);

  lidar->loop();

  bool ros_ok = spinMicroROS();
  bool ros_connected_now = (ros_ok && agent_state == AGENT_CONNECTED);
  if (was_ros_connected && !ros_connected_now) {
    resetSessionTimingState();
  } else if (!was_ros_connected && ros_connected_now) {
    ping_fail_count   = 0;
    ping_prev_time_us = esp_timer_get_time();
    sync_prev_time_us = isTimeSynced() ? ping_prev_time_us : 0;
  }
  was_ros_connected = ros_connected_now;

  // 1. Gửi dữ liệu odometry/TF trước để buffer TF luôn có sẵn mốc mới nhất
  spinTelem();

  // 2. Chỉ phát LiDAR khi đã đồng bộ giờ và có >= 4 mốc TF (~150ms) trong buffer PC
  if (ros_connected_now && isTimeSynced() && tf_published_count >= 4) {
    if (!tx_scan_active && lidar->consumeReadyScan(scan_transfer_buf, &scan_transfer_period_s)) {
      int64_t now_ms    = rmw_uros_epoch_millis();
      int64_t period_ms = (int64_t)roundf(constrain(scan_transfer_period_s, 0.05f, 0.50f) * 1000.0f);
      // Gắn stamp về xấp xỉ thời điểm bắt đầu vòng quét để SLAM/AMCL khớp đúng góc khi xe đang quay
      int64_t target_ms = now_ms - period_ms;

      if (last_scan_stamp_ms > 0 && (last_scan_stamp_ms - now_ms) > 2000LL) {
        last_scan_stamp_ms = 0;
      }
      if (first_tf_stamp_ms > 0 && target_ms < first_tf_stamp_ms) {
        target_ms = first_tf_stamp_ms;
      }
      if (last_scan_stamp_ms > 0 && target_ms <= last_scan_stamp_ms) {
        target_ms = last_scan_stamp_ms + 1;
      }

      if (now_ms > 1577836800000LL && now_ms < 2147000000000LL && target_ms <= now_ms) {
        scan_pub_stamp     = makeRosStampFromMs(target_ms);
        last_scan_stamp_ms = target_ms;
        tx_scan_active     = true;
        tx_chunk_idx       = 0;
        last_chunk_tx_us   = 0;
      }
    }

    // Truyền đủ 4 chunk xen kẽ, mỗi chunk cách nhau 4ms (chú ý truyền con trỏ đầu mảng scan_transfer_buf)
    if (tx_scan_active &&
        (last_chunk_tx_us == 0 || (esp_timer_get_time() - last_chunk_tx_us >= cfg.LIDAR_CHUNK_INTERVAL_US))) {
      publishLaserScanChunk(
        tx_chunk_idx,
        scan_transfer_buf,
        scan_transfer_period_s,
        scan_pub_stamp
      );
      last_chunk_tx_us = esp_timer_get_time();
      tx_chunk_idx++;
      if (tx_chunk_idx >= CONFIG::LIDAR_CHUNKS) {
        tx_scan_active = false;
      }
    }
  }

  // 3. Không cho ping/sync và MQ2 chạy chen vào giữa lúc đang gửi 4 chunk LiDAR; xả UART trước/sau
  if (!tx_scan_active) {
    lidar->loop();
    spinPing();
    lidar->loop();
    mq2_loop();
    lidar->loop();
  }

  // Đổi thành false nếu muốn test chạy xe khi chưa cắm MQ-2 (tránh chân GPIO 34 thả nổi khóa bánh)
  bool mq2_alarm_stop = (!mq2_is_warming_up() && mq2_is_alarm());

  if (!wifi_ok || !ros_connected_now || mq2_alarm_stop) {
    was_timed_out = true;
    ramp_target_rpm_left  = 0.0f;
    ramp_target_rpm_right = 0.0f;
    setMotorSpeeds(0.0f, 0.0f);
  } else {
    bool cmd_timed_out = (millis() - last_cmd_vel_ms > cfg.CMD_VEL_TIMEOUT_MS);
    if (cmd_timed_out) {
      if (!was_timed_out) {
        was_timed_out = true;
        setRampTarget(0.0f, 0.0f);
      }
    } else {
      was_timed_out = false;
    }
    updateSpeedRamp();
  }

  motorLeft.update();
  motorRight.update();
}
