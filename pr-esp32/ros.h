#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <cmath>
#include <esp_mac.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/transform_stamped.h>
#include <tf2_msgs/msg/tf_message.h>
#include "robot_config.h"
#include "util.h"

extern CONFIG cfg;

#define RCL_RET(fn) { rcl_ret_t temp_rc = fn; \
  if (temp_rc != RCL_RET_OK) return temp_rc; }

enum AgentState {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
};

static AgentState agent_state = WAITING_AGENT;
static unsigned long last_wait_ping_ms = 0;
static uint32_t scan_pub_fail_count = 0;
static uint32_t tf_pub_fail_count   = 0;
static uint32_t last_scan_err_ms    = 0;
static uint32_t last_tf_err_ms      = 0;

rcl_publisher_t    scan_pub;
rcl_publisher_t    tf_pub;
rcl_publisher_t    vel_pub;
rcl_subscription_t twist_sub;

sensor_msgs__msg__LaserScan scan_msg  = {0};
tf2_msgs__msg__TFMessage    tf_msg    = {0};
geometry_msgs__msg__Twist   vel_msg   = {0};
geometry_msgs__msg__Twist   twist_msg = {0};

rclc_support_t  support;
rcl_allocator_t allocator;
rclc_executor_t executor;
rcl_node_t      node;

static rclc_subscription_callback_t user_twist_cb = nullptr;

inline bool isTimeSynced() {
  int64_t ms = rmw_uros_epoch_millis();
  // Hợp lệ từ 01/01/2020 đến trước giới hạn int32 (năm 2038)
  return (ms > 1577836800000LL && ms < 2147000000000LL);
}

inline builtin_interfaces__msg__Time makeRosStampFromMs(int64_t time_ms) {
  builtin_interfaces__msg__Time stamp;
  if (time_ms < 0) time_ms = 0;
  stamp.sec     = (int32_t)(time_ms / 1000LL);
  stamp.nanosec = (uint32_t)((time_ms % 1000LL) * 1000000LL);
  return stamp;
}

inline uint32_t getAndResetScanPubFails() {
  uint32_t v = scan_pub_fail_count;
  scan_pub_fail_count = 0;
  return v;
}

inline uint32_t getAndResetTfPubFails() {
  uint32_t v = tf_pub_fail_count;
  tf_pub_fail_count = 0;
  return v;
}

rcl_ret_t syncRosTime() {
  rcl_ret_t rc = rmw_uros_sync_session(cfg.UROS_TIME_SYNC_TIMEOUT_MS);
  int64_t time_ms = rmw_uros_epoch_millis();
  char buf[72];
  // KHÔNG gọi settimeofday() ở đây vì micro-ROS tự lưu offset trên đồng hồ hệ thống;
  // gọi settimeofday() sẽ làm nhân đôi timestamp và tràn int32 thành số âm.
  if (rc == RCL_RET_OK && time_ms > 1577836800000LL && time_ms < 2147000000000LL) {
    snprintf(buf, sizeof(buf), "Time synced OK, epoch_s=%lld", (long long)(time_ms / 1000LL));
    printlnNB(String(buf));
  } else {
    snprintf(buf, sizeof(buf), "WARN: Time sync rc=%d, epoch_s=%lld",
             (int)rc, (long long)(time_ms / 1000LL));
    printlnNB(String(buf));
  }
  return rc;
}

inline bool pingAgent() {
  return (rmw_uros_ping_agent(cfg.UROS_PING_TIMEOUT_MS, 1) == RCL_RET_OK);
}

void initRosMessagesMemory() {
  const float base_inc  = 6.28318530718f / (float)CONFIG::LIDAR_TOTAL_BINS;
  const float chunk_inc = base_inc * (float)CONFIG::LIDAR_CHUNKS;

  scan_msg.header.frame_id.data     = (char*)"laser_frame";
  scan_msg.header.frame_id.size     = strlen("laser_frame");
  scan_msg.header.frame_id.capacity = 12;
  scan_msg.angle_min       = 0.0f;
  scan_msg.angle_increment = chunk_inc;
  scan_msg.angle_max       = chunk_inc * (float)(CONFIG::LIDAR_CHUNK_BINS - 1);
  scan_msg.range_min       = 0.20f;
  scan_msg.range_max       = 12.0f;

  if (scan_msg.ranges.data == nullptr) {
    scan_msg.ranges.data = (float*) malloc(CONFIG::LIDAR_CHUNK_BINS * sizeof(float));
  }
  if (scan_msg.ranges.data != nullptr) {
    scan_msg.ranges.capacity = CONFIG::LIDAR_CHUNK_BINS;
    scan_msg.ranges.size     = CONFIG::LIDAR_CHUNK_BINS;
    for (int i = 0; i < CONFIG::LIDAR_CHUNK_BINS; i++) {
      scan_msg.ranges.data[i] = INFINITY;
    }
  } else {
    Serial.println("ERROR: Failed to allocate scan_msg.ranges buffer!");
  }

  if (tf_msg.transforms.data == nullptr) {
    tf_msg.transforms.data = (geometry_msgs__msg__TransformStamped*) malloc(sizeof(geometry_msgs__msg__TransformStamped));
  }
  if (tf_msg.transforms.data != nullptr) {
    tf_msg.transforms.capacity = 1;
    tf_msg.transforms.size     = 1;
    memset(tf_msg.transforms.data, 0, sizeof(geometry_msgs__msg__TransformStamped));
    tf_msg.transforms.data[0].header.frame_id.data     = (char*)"odom";
    tf_msg.transforms.data[0].header.frame_id.size     = strlen("odom");
    tf_msg.transforms.data[0].header.frame_id.capacity = 5;
    tf_msg.transforms.data[0].child_frame_id.data      = (char*)"base_link";
    tf_msg.transforms.data[0].child_frame_id.size      = strlen("base_link");
    tf_msg.transforms.data[0].child_frame_id.capacity  = 10;
  } else {
    Serial.println("ERROR: Failed to allocate tf_msg.transforms buffer!");
  }
}

rcl_ret_t createMicroROSEntities() {
  allocator = rcl_get_default_allocator();
  memset(&support, 0, sizeof(support));
  node      = rcl_get_zero_initialized_node();
  scan_pub  = rcl_get_zero_initialized_publisher();
  tf_pub    = rcl_get_zero_initialized_publisher();
  vel_pub   = rcl_get_zero_initialized_publisher();
  twist_sub = rcl_get_zero_initialized_subscription();
  executor  = rclc_executor_get_zero_initialized_executor();

  rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
  RCL_RET(rcl_init_options_init(&init_options, allocator));
  rmw_init_options_t* rmw_options = rcl_init_options_get_rmw_init_options(&init_options);

  uint8_t mac[6] = {0};
  esp_efuse_mac_get_default(mac);
  uint32_t client_key = ((uint32_t)mac[1] << 24) | ((uint32_t)mac[2] << 16) |
                        ((uint32_t)mac[3] << 8)  | (uint32_t)mac[4];
  client_key = (client_key << 6) | (mac[5] >> 2);
  rmw_uros_options_set_client_key(client_key, rmw_options);

  rcl_ret_t rc = rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
  rcl_init_options_fini(&init_options);
  if (rc != RCL_RET_OK) return rc;

  RCL_RET(rclc_node_init_default(&node, cfg.node_name, "", &support));

  // Telemetry tần số cao -> BEST_EFFORT tránh nghẽn UDP/retransmit
  RCL_RET(rclc_publisher_init_best_effort(&scan_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan), "/scan_chunk"));

  RCL_RET(rclc_publisher_init_best_effort(&tf_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(tf2_msgs, msg, TFMessage), "/tf_raw"));

  RCL_RET(rclc_publisher_init_best_effort(&vel_pub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/odom_vel"));

  // /cmd_vel -> RELIABLE (default) để không rớt lệnh dừng
  RCL_RET(rclc_subscription_init_default(&twist_sub, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel"));

  RCL_RET(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCL_RET(rclc_executor_add_subscription(&executor, &twist_sub, &twist_msg,
    user_twist_cb, ON_NEW_DATA));

  syncRosTime();

  Serial.print("micro-ROS client key 0x");
  Serial.println(client_key, HEX);
  return RCL_RET_OK;
}

void destroyMicroROSEntities() {
  rcl_publisher_fini(&scan_pub, &node);
  rcl_publisher_fini(&tf_pub, &node);
  rcl_publisher_fini(&vel_pub, &node);
  rcl_subscription_fini(&twist_sub, &node);
  rclc_executor_fini(&executor);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
}

void setupMicroROS(rclc_subscription_callback_t twist_sub_callback) {
  user_twist_cb = twist_sub_callback;
  initRosMessagesMemory();

  Serial.print("Connecting WiFi & micro-ROS transport to ");
  Serial.println(cfg.dest_ip);
  set_microros_wifi_transports(cfg.ssid, cfg.pass, cfg.dest_ip, cfg.dest_port);

  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  Serial.print("WiFi connected, IP ");
  Serial.println(WiFi.localIP());
  printWiFiChannel();
}

bool spinMicroROS() {
  if (WiFi.status() != WL_CONNECTED) return false;

  switch (agent_state) {
    case WAITING_AGENT:
      if (millis() - last_wait_ping_ms >= cfg.UROS_PING_RETRY_MS) {
        last_wait_ping_ms = millis();
        if (pingAgent()) {
          agent_state = AGENT_AVAILABLE;
        }
      }
      return false;

    case AGENT_AVAILABLE:
      if (createMicroROSEntities() == RCL_RET_OK) {
        agent_state = AGENT_CONNECTED;
        Serial.println("Micro-ROS initialized & connected!");
        return true;
      } else {
        destroyMicroROSEntities();
        agent_state = WAITING_AGENT;
        return false;
      }

    case AGENT_CONNECTED:
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1));
      return true;

    case AGENT_DISCONNECTED:
      Serial.println("Micro-ROS agent lost, reconnecting...");
      destroyMicroROSEntities();
      agent_state = WAITING_AGENT;
      last_wait_ping_ms = millis();
      return false;
  }
  return false;
}

// Gửi xen kẽ: chunk k chứa các tia k, k+4, k+8, ..., k+356 (để mất 1 gói vẫn phủ kín 360°)
bool publishLaserScanChunk(uint8_t chunk_idx, const float *full_scan_ranges,
  float scan_period_s, const builtin_interfaces__msg__Time &stamp) {
  if (agent_state != AGENT_CONNECTED || chunk_idx >= CONFIG::LIDAR_CHUNKS) return false;
  if (scan_msg.ranges.data == nullptr || full_scan_ranges == nullptr) return false;

  const float base_inc  = 6.28318530718f / (float)CONFIG::LIDAR_TOTAL_BINS;
  const float chunk_inc = base_inc * (float)CONFIG::LIDAR_CHUNKS;
  const float angle_min = base_inc * (float)chunk_idx;

  scan_msg.header.stamp    = stamp;
  scan_msg.angle_min       = angle_min;
  scan_msg.angle_increment = chunk_inc;
  scan_msg.angle_max       = angle_min + chunk_inc * (float)(CONFIG::LIDAR_CHUNK_BINS - 1);
  scan_msg.scan_time       = constrain(scan_period_s, 0.05f, 0.50f);
  scan_msg.time_increment  = scan_msg.scan_time / (float)(CONFIG::LIDAR_TOTAL_BINS - 1);

  for (uint16_t i = 0; i < CONFIG::LIDAR_CHUNK_BINS; i++) {
    uint16_t src_idx = chunk_idx + i * CONFIG::LIDAR_CHUNKS;
    float r = full_scan_ranges[src_idx];
    if (std::isnan(r) || (std::isinf(r) && r < 0.0f)) {
      r = NAN;
    } else if (std::isfinite(r) && (r < 0.20f || r > 12.0f)) {
      r = NAN;
    }
    scan_msg.ranges.data[i] = r;
  }

  rcl_ret_t rc = rcl_publish(&scan_pub, &scan_msg, NULL);
  if (rc != RCL_RET_OK) {
    scan_pub_fail_count++;
    uint32_t now_ms = millis();
    if (now_ms - last_scan_err_ms >= 2000) {
      last_scan_err_ms = now_ms;
      printlnNB(String("WARN: /scan_chunk publish failed, rc=") + String((int)rc));
    }
    return false;
  }
  return true;
}

bool publishOdometryAndVel(float x, float y, float yaw, float vx, float wz,
  const builtin_interfaces__msg__Time &stamp) {
  if (agent_state != AGENT_CONNECTED || tf_msg.transforms.data == nullptr) return false;
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
      !std::isfinite(vx) || !std::isfinite(wz)) {
    return false;
  }

  tf_msg.transforms.data[0].header.stamp            = stamp;
  tf_msg.transforms.data[0].transform.translation.x = x;
  tf_msg.transforms.data[0].transform.translation.y = y;
  tf_msg.transforms.data[0].transform.rotation.z    = sin(yaw * 0.5f);
  tf_msg.transforms.data[0].transform.rotation.w    = cos(yaw * 0.5f);

  rcl_ret_t rc_tf = rcl_publish(&tf_pub, &tf_msg, NULL);
  if (rc_tf != RCL_RET_OK) {
    tf_pub_fail_count++;
    uint32_t now_ms = millis();
    if (now_ms - last_tf_err_ms >= 2000) {
      last_tf_err_ms = now_ms;
      printlnNB(String("WARN: /tf_raw publish failed, rc=") + String((int)rc_tf));
    }
    return false;
  }

  vel_msg.linear.x  = vx;
  vel_msg.angular.z = wz;
  rcl_ret_t rc_vel = rcl_publish(&vel_pub, &vel_msg, NULL);
  if (rc_vel != RCL_RET_OK) {
    tf_pub_fail_count++;
    uint32_t now_ms = millis();
    if (now_ms - last_tf_err_ms >= 2000) {
      last_tf_err_ms = now_ms;
      printlnNB(String("WARN: /odom_vel publish failed, rc=") + String((int)rc_vel));
    }
  }

  return true;
}