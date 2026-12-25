#pragma once
#include <Arduino.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include "robot_config.h"

extern CONFIG cfg;

inline bool setPinDrive(uint8_t pin, gpio_drive_cap_t strength = GPIO_DRIVE_CAP_0) {
  if (pin == cfg.UNDEFINED_GPIO) return false;
  return gpio_set_drive_capability((gpio_num_t)pin, strength) == ESP_OK;
}

inline bool setPinMode(uint8_t pin, uint8_t mode,
  gpio_drive_cap_t strength = GPIO_DRIVE_CAP_0) {
  if (pin == cfg.UNDEFINED_GPIO) return false;
  pinMode(pin, mode);
  return mode == INPUT ? true : setPinDrive(pin, strength);
}

inline float absMin(float a, float b_abs) {
  float a_abs = abs(a);
  float min_abs = min(a_abs, b_abs);
  return a >= 0 ? min_abs : -min_abs;
}

inline void printlnNB(const String & s = "") {
  if ((uint16_t)Serial.availableForWrite() >= s.length() + 2) {
    Serial.println(s);
  }
}

inline void printNB(const String & s) {
  if ((uint16_t)Serial.availableForWrite() >= s.length()) {
    Serial.print(s);
  }
}

inline void printWiFiChannel() {
  uint8_t primary_ch;
  wifi_second_chan_t secondary_ch;
  if (esp_wifi_get_channel(&primary_ch, &secondary_ch) == ESP_OK) {
    Serial.print("WiFi channel ");
    Serial.print(primary_ch);
    Serial.print(", RSSI ");
    Serial.print(WiFi.RSSI());
    Serial.println(" dBm");
  }
}

inline const String reset_reason_to_string(int reason) {
  switch ((esp_reset_reason_t)reason) {
    case ESP_RST_UNKNOWN   : return "ESP_RST_UNKNOWN";
    case ESP_RST_POWERON   : return "ESP_RST_POWERON";
    case ESP_RST_EXT       : return "ESP_RST_EXT";
    case ESP_RST_SW        : return "ESP_RST_SW";
    case ESP_RST_PANIC     : return "ESP_RST_PANIC";
    case ESP_RST_INT_WDT   : return "ESP_RST_INT_WDT";
    case ESP_RST_TASK_WDT  : return "ESP_RST_TASK_WDT";
    case ESP_RST_WDT       : return "ESP_RST_WDT";
    case ESP_RST_DEEPSLEEP : return "ESP_RST_DEEPSLEEP";
    case ESP_RST_BROWNOUT  : return "ESP_RST_BROWNOUT (Sut ap nguon!)";
    case ESP_RST_SDIO      : return "ESP_RST_SDIO";
    default                : return String(reason);
  }
}