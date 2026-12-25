#pragma once
#include <Arduino.h>

class CONFIG {
public:
  // --- 1. Cấu hình Wi-Fi & micro-ROS Agent ---
  // Lưu ý: nếu đổi sang router Wi-Fi khác Ubuntu Hotspot, cập nhật dest_ip theo `hostname -I`
  char ssid[32]         = "protein";
  char pass[32]         = "t1234567.";
  char dest_ip[16]      = "10.42.0.1";
  uint16_t dest_port    = 8888;
  const char* node_name = "esp32_robot_node";

  // --- 2. Kênh & tần số PWM (5 kHz + 10-bit tối ưu cho L298N) ---
  enum pwm_channel {
    MOT_PWM_LEFT_CHANNEL  = 0,
    MOT_PWM_RIGHT_CHANNEL = 1,
  };
  static const uint32_t MOT_PWM_FREQ   = 5000;
  static const uint8_t  MOT_PWM_BITS   = 10;
  static const uint32_t MONITOR_BAUD   = 115200;
  static const uint8_t  UNDEFINED_GPIO = 255;

  // --- 3. Chu kỳ tác vụ & Timeout an toàn ---
  static const uint32_t UROS_PING_RETRY_MS        = 500;           // Chờ 500ms giữa các lần ping khi chưa kết nối
  static const uint32_t UROS_PING_PUB_PERIOD_US   = 15000 * 1000;  // 15s kiểm tra Agent còn sống
  static const uint32_t UROS_PING_TIMEOUT_MS      = 50;
  static const uint32_t UROS_TELEM_PUB_PERIOD_US  = 50 * 1000;     // 20 Hz phát /tf_raw và /odom_vel
  static const uint32_t UROS_TIME_SYNC_PERIOD_US  = 60000 * 1000;  // Đồng bộ giờ mỗi 60s
  static const uint32_t UROS_TIME_SYNC_RETRY_US   = 2000 * 1000;   // Thử lại mỗi 2s nếu chưa sync xong
  static const uint32_t UROS_TIME_SYNC_TIMEOUT_MS = 100;
  static const uint32_t CMD_VEL_TIMEOUT_MS        = 400;           // Hotspot native Ubuntu 20.04 ổn định
  static const uint32_t SPIN_TELEM_STATS          = 100;

  // --- 4. Sơ đồ chân & Cấu hình chia gói xen kẽ HCLidar X1/X2M ---
  static const uint16_t LIDAR_SERIAL_RX_BUF_LEN = 4096;  // Chứa ~355ms dữ liệu ở 115200 baud (tránh tràn lúc ping/sync)
  static const uint32_t LIDAR_BAUD              = 115200;
  static const uint16_t LIDAR_TOTAL_BINS        = 360;   // 1 độ/tia
  static const uint8_t  LIDAR_CHUNKS            = 4;     // 4 gói xen kẽ × 90 tia (< 460B/gói UDP)
  static const uint16_t LIDAR_CHUNK_BINS        = 90;
  static const uint16_t LIDAR_MIN_VALID_POINTS  = 30;    // Chặn gói nhiễu nhảy góc gây vòng quét rỗng
  static const uint32_t LIDAR_CHUNK_INTERVAL_US = 4000;  // Cách nhau 4ms giữa mỗi chunk (tổng 12ms/vòng)
  uint8_t lidar_gpio_rx      = 16;
  uint8_t lidar_gpio_tx      = 17;
  float   lidar_center_angle = 28.5f;

  // --- 5. Sơ đồ chân Mạch cầu H L298N (đã hoán đổi trái <-> phải) ---
  uint8_t mot_left_drv_gpio_ena  = 27;  // ENB -> OUT3, OUT4 (bánh trái thực tế)
  uint8_t mot_left_drv_gpio_in1  = 33;  // IN3
  uint8_t mot_left_drv_gpio_in2  = 32;  // IN4

  uint8_t mot_right_drv_gpio_enb = 22;  // ENA -> OUT1, OUT2 (bánh phải thực tế)
  uint8_t mot_right_drv_gpio_in3 = 23;  // IN1
  uint8_t mot_right_drv_gpio_in4 = 21;  // IN2

  // --- 6. Sơ đồ chân Encoder JGA25-370 (đã hoán đổi trái <-> phải) ---
  uint8_t mot_left_enc_gpio_a  = 19;    // Encoder bánh trái thực tế
  uint8_t mot_left_enc_gpio_b  = 18;
  uint8_t mot_right_enc_gpio_a = 26;    // Encoder bánh phải thực tế
  uint8_t mot_right_enc_gpio_b = 25;
  
  bool mot_left_drv_reverse  = true;
  bool mot_right_drv_reverse = true;
  bool mot_left_enc_reverse  = true;
  bool mot_right_enc_reverse = true;


  // --- 7. Thông số cơ khí & PID động cơ JGA25-370 (thang chuẩn 0..255) ---
  float base_wheel_dia          = 0.065f;  // Đường kính bánh xe (m)
  float base_wheel_track        = 0.2525f; // Khoảng cách tâm 2 bánh (m)
  float base_wheel_accel_max    = 0.40f;   // Gia tốc tối đa (m/s^2)
  float motor_rpm_max           = 74.5f;   // Tốc độ tối đa (RPM) -> ~0.2535 m/s
  float motor_encoder_tpr       = 820.0f;  // Số xung/vòng bánh xe (1x RISING)
  float motor_driver_pid_period = 0.02f;   // Chu kỳ PID 20ms (50 Hz)
  float motor_driver_pid_kp     = 2.2f;
  float motor_driver_pid_ki     = 1.8f;
  float motor_driver_pid_kd     = 0.0f;
  float motor_driver_pid_kpm    = 0.4f;
  int   motor_min_pwm           = 75;      // Bù ma sát tĩnh (thang 0..255, tự nhân lên 10-bit khi xuất)

  float wheel_radius;
  float wheel_perim_len_div60;
  float wheel_perim_len_div60_recip;
  float base_wheel_track_recip;
  float speed_diff_to_us;

  static_assert(LIDAR_TOTAL_BINS == LIDAR_CHUNKS * LIDAR_CHUNK_BINS,
    "LIDAR_TOTAL_BINS must equal LIDAR_CHUNKS * LIDAR_CHUNK_BINS");

  CONFIG() {
    setWheelDia(base_wheel_dia);
    setWheelTrack(base_wheel_track);
    setMaxWheelAccel(base_wheel_accel_max);
  }

  void setWheelDia(float wheel_dia) {
    base_wheel_dia = wheel_dia;
    wheel_radius = wheel_dia * 0.5f;
    wheel_perim_len_div60 = PI * wheel_dia / 60.0f;
    wheel_perim_len_div60_recip = 1.0f / wheel_perim_len_div60;
  }

  void setWheelTrack(float wheel_track) {
    base_wheel_track = wheel_track;
    base_wheel_track_recip = 1.0f / wheel_track;
  }

  void setMaxWheelAccel(float max_wheel_accel) {
    base_wheel_accel_max = max_wheel_accel;
    speed_diff_to_us = 1e6f / max_wheel_accel;
  }

  float speed_to_rpm(float speed_ms) {
    return speed_ms * wheel_perim_len_div60_recip;
  }

  float rpm_to_speed(float rpm) {
    return rpm * wheel_perim_len_div60;
  }

  void twistToWheelSpeeds(float speed_lin_x, float speed_ang_z,
    float *speed_right, float *speed_left) {
    float ang_component = speed_ang_z * base_wheel_track * 0.5f;
    *speed_right = speed_lin_x + ang_component;
    *speed_left  = speed_lin_x - ang_component;
  }
};