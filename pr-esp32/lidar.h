#pragma once
#include <Arduino.h>
#include <cmath>
#include "robot_config.h"
#include "util.h"

extern CONFIG cfg;

class HCLidarDriver {
private:
  uint8_t  frame[200];
  int      state          = 0;
  int      frame_idx      = 0;
  int      unitDataSize   = 0;
  int      dataNum        = 0;
  int      payload_len    = 0;
  float    last_raw_angle = 0.0f;

  float    acc_ranges[CONFIG::LIDAR_TOTAL_BINS];
  float    ready_ranges[CONFIG::LIDAR_TOTAL_BINS];
  uint16_t acc_point_count     = 0;
  bool     scan_ready          = false;
  bool     has_points          = false;
  uint32_t last_scan_ms        = 0;
  float    scan_freq_hz        = -1.0f;
  float    scan_period_s       = 0.15f;
  float    ready_scan_period_s = 0.15f;

  void resetAccumulator() {
    for (int k = 0; k < CONFIG::LIDAR_TOTAL_BINS; k++) {
      acc_ranges[k] = INFINITY;
    }
    acc_point_count = 0;
    has_points = false;
  }

  void finishFullRotation(uint32_t now_ms) {
    if (acc_point_count >= CONFIG::LIDAR_MIN_VALID_POINTS) {
      if (last_scan_ms > 0 && now_ms > last_scan_ms) {
        uint32_t dt_ms = now_ms - last_scan_ms;
        // Chỉ cập nhật tần số quét trong dải hợp lệ (2 Hz .. 20 Hz)
        if (dt_ms >= 50 && dt_ms <= 500) {
          float inst_hz = 1000.0f / (float)dt_ms;
          scan_freq_hz  = (scan_freq_hz < 0.0f) ? inst_hz : (0.8f * scan_freq_hz + 0.2f * inst_hz);
          scan_period_s = 1.0f / scan_freq_hz;
        }
      }
      last_scan_ms = now_ms;

      memcpy(ready_ranges, acc_ranges, sizeof(acc_ranges));
      ready_scan_period_s = constrain(scan_period_s, 0.05f, 0.50f);
      scan_ready = true;
    }
    resetAccumulator();
  }

public:
  HCLidarDriver() {
    resetAccumulator();
    for (int k = 0; k < CONFIG::LIDAR_TOTAL_BINS; k++) {
      ready_ranges[k] = INFINITY;
    }
  }

  float getCurrentScanFreqHz() const { return scan_freq_hz; }

  bool consumeReadyScan(float *dst_ranges, float *dst_period_s) {
    if (!scan_ready || dst_ranges == nullptr) return false;
    memcpy(dst_ranges, ready_ranges, sizeof(ready_ranges));
    if (dst_period_s) *dst_period_s = ready_scan_period_s;
    scan_ready = false;
    return true;
  }

  void loop() {
    uint32_t now_ms = millis();

    while (Serial2.available()) {
      uint8_t b = Serial2.read();

      if (state == 0 && b == 0x55) {
        state = 1;
      } else if (state == 1 && b == 0xAA) {
        state = 2;
      } else if (state == 2) {
        if (b == 0x02) unitDataSize = 2;
        else if (b == 0x03) unitDataSize = 3;
        else if (b == 0x07) unitDataSize = 4;
        else { state = 0; continue; }
        frame[0] = b;
        state = 3;
      } else if (state == 3) {
        dataNum = b;
        frame[1] = b;
        payload_len = dataNum * unitDataSize + 8;
        if (dataNum == 0 || dataNum > 40 || payload_len + 2 > (int)sizeof(frame)) {
          state = 0;
          continue;
        }
        frame_idx = 2;
        state = 4;
      } else if (state == 4) {
        frame[frame_idx++] = b;
        if (frame_idx >= payload_len + 2) {
          int id_LA = 6 + dataNum * unitDataSize;
          // Kiểm tra byte MSB góc đầu/cuối hợp lệ [0xA0..0xFA] (0..360 độ)
          if (frame[5] >= 0xA0 && frame[5] <= 0xFA &&
              frame[id_LA + 1] >= 0xA0 && frame[id_LA + 1] <= 0xFA) {
            float FA = (frame[5] - 0xA0 + frame[4] / 256.0f) * 4.0f;
            float LA = (frame[id_LA + 1] - 0xA0 + frame[id_LA] / 256.0f) * 4.0f;

            if (LA < FA) LA += 360.0f;
            float dSpan = LA - FA;
            if (dSpan >= 0.0f && dSpan <= 60.0f) {
              float dAngle = (dataNum > 1) ? (dSpan / (dataNum - 1)) : 0.0f;

              for (int i = 0; i < dataNum; i++) {
                float angle_cur = fmodf(FA + dAngle * i + cfg.lidar_center_angle, 360.0f);
                if (angle_cur < 0.0f) angle_cur += 360.0f;

                if (has_points && angle_cur < last_raw_angle && (last_raw_angle - angle_cur) > 180.0f) {
                  finishFullRotation(now_ms);
                }
                last_raw_angle = angle_cur;

                int data_idx = 6 + i * unitDataSize;
                uint8_t dist_hi = frame[data_idx + 1];
                // Loại điểm cờ lỗi phần cứng
                if (dist_hi & 0x80) continue;

                uint16_t dist = ((dist_hi & 0x3F) << 8) | frame[data_idx];

                float reversed_angle = 360.0f - angle_cur;
                if (reversed_angle < 0.0f) reversed_angle += 360.0f;
                if (reversed_angle >= 360.0f) reversed_angle -= 360.0f;

                int index = (int)roundf(reversed_angle / (360.0f / (float)CONFIG::LIDAR_TOTAL_BINS));
                if (index < 0 || index >= CONFIG::LIDAR_TOTAL_BINS) index = 0;

                // Lọc >= 200mm tránh phản xạ khung/bánh sau xe
                if (dist >= 200 && dist <= 12000) {
                  float r = dist / 1000.0f;
                  if (std::isinf(acc_ranges[index])) {
                    acc_ranges[index] = r;
                    acc_point_count++;
                  } else if (r < acc_ranges[index]) {
                    acc_ranges[index] = r;
                  }
                  has_points = true;
                }
              }
            }
          }
          state = 0;
        }
      } else {
        state = 0;
      }
    }

    // LiDAR kẹt/mất nguồn > 800ms -> xóa bộ đệm, không phát dữ liệu cũ
    if (last_scan_ms > 0 && (now_ms - last_scan_ms > 800)) {
      resetAccumulator();
      last_scan_ms = 0;
      scan_freq_hz = -1.0f;
    }
  }
};

HCLidarDriver hclidar_instance;
HCLidarDriver *lidar = &hclidar_instance;

void setupLIDAR() {
  Serial2.setRxBufferSize(cfg.LIDAR_SERIAL_RX_BUF_LEN);
  Serial2.begin(cfg.LIDAR_BAUD, SERIAL_8N1, cfg.lidar_gpio_rx, cfg.lidar_gpio_tx);
  setPinDrive(cfg.lidar_gpio_tx, GPIO_DRIVE_CAP_0);
  Serial.println("HCLidar UART2 initialized (RX=16, TX=17, 115200 baud, 360 bins, 4096B RX buf)");
}
