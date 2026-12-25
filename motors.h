#pragma once
#include <Arduino.h>
#include "robot_config.h"
#include "util.h"

extern CONFIG cfg;

class MotorController {
public:
  typedef void (*PWMCallback)(MotorController*, float);

private:
  volatile long encoder_ticks = 0;
  long          prev_ticks    = 0;
  uint32_t      last_update_us = 0;

  float target_rpm      = 0.0f;
  float prev_target_rpm = 0.0f;
  float current_rpm     = 0.0f;
  float current_pwm     = 0.0f;
  float prev_rpm        = 0.0f;
  float integral        = 0.0f;

  float max_rpm     = 74.5f;
  float encoder_tpr = 820.0f;
  float kp = 2.2f, ki = 1.8f, kd = 0.0f, kpm = 0.4f;
  uint32_t period_us = 20000;
  int min_pwm = 75;

  bool rev_motor   = false;
  bool rev_encoder = false;
  PWMCallback pwm_cb = nullptr;

public:
  void setPWMCallback(PWMCallback cb) { pwm_cb = cb; }
  void setMaxRPM(float rpm) { max_rpm = rpm; }
  float getMaxRPM() const { return max_rpm; }
  void setEncoderTPR(float tpr) { encoder_tpr = tpr; }
  float getEncoderTPR() const { return encoder_tpr; }
  void reverseMotor(bool rev) { rev_motor = rev; }
  void reverseEncoder(bool rev) { rev_encoder = rev; }

  void setPIDConfig(float _kp, float _ki, float _kd, float period_sec, float _kpm, int _min_pwm) {
    kp = _kp; ki = _ki; kd = _kd; kpm = _kpm;
    period_us = (uint32_t)(period_sec * 1e6f);
    min_pwm = _min_pwm;
  }

  void IRAM_ATTR tickEncoder(bool forward) {
    if (rev_encoder) forward = !forward;
    if (forward) encoder_ticks++;
    else encoder_ticks--;
  }

  long getEncoderValue() {
    noInterrupts();
    long val = encoder_ticks;
    interrupts();
    return val;
  }

  float getShaftAngle() {
    return (float)getEncoderValue() * (2.0f * PI / encoder_tpr);
  }

  void setTargetRPM(float rpm) {
    target_rpm = constrain(rpm, -max_rpm, max_rpm);
  }

  float getTargetRPM() const { return target_rpm; }
  float getCurrentRPM() const { return current_rpm; }
  float getCurrentPWM() const { return current_pwm; }

  void update() {
    uint32_t now_us = micros();
    if (last_update_us == 0) {
      last_update_us = now_us;
      return;
    }
    uint32_t dt_us = now_us - last_update_us;
    if (dt_us < period_us) return;

    float dt = dt_us * 1e-6f;
    last_update_us = now_us;

    long cur_ticks = getEncoderValue();
    long d_ticks = cur_ticks - prev_ticks;
    prev_ticks = cur_ticks;

    float raw_rpm = ((float)d_ticks / encoder_tpr) / dt * 60.0f;
    // Lọc EMA giảm gợn lượng tử xung ở tốc độ quay chậm của Nav2
    current_rpm = (fabs(target_rpm) < 0.5f && d_ticks == 0)
                    ? 0.0f
                    : (0.65f * raw_rpm + 0.35f * current_rpm);

    if (fabs(target_rpm) < 0.5f) {
      integral = 0.0f;
      prev_rpm = current_rpm;
      prev_target_rpm = 0.0f;
      current_pwm = 0.0f;
      if (pwm_cb) pwm_cb(this, 0.0f);
      return;
    }

    // Xả tích phân khi đổi chiều
    if (target_rpm * prev_target_rpm < 0.0f) {
      integral = 0.0f;
    }
    prev_target_rpm = target_rpm;

    // Giới hạn dt cho I/D để tránh tích phân bùng nổ nếu Wi-Fi/micro-ROS khựng
    float dt_pid = (dt > 0.1f) ? 0.1f : dt;
    float err = target_rpm - current_rpm;
    integral = constrain(integral + ki * err * dt_pid, -150.0f, 150.0f);
    if (fabs(current_rpm) > fabs(target_rpm) && (current_rpm * target_rpm > 0.0f)) {
      integral *= 0.85f;
    }

    float d_meas = (current_rpm - prev_rpm) / dt_pid;
    prev_rpm = current_rpm;

    float ff = (target_rpm / max_rpm) * (255.0f - min_pwm);
    float out = ff + kp * err + integral - kpm * current_rpm - kd * d_meas;
    out += (target_rpm > 0.0f) ? min_pwm : -min_pwm;

    // Ngăn giật ngược bánh xe khi chỉ overshoot nhẹ lúc chạy chậm
    if (target_rpm > 0.0f && out < 0.0f && current_rpm < target_rpm * 1.15f) {
      out = 0.0f;
    } else if (target_rpm < 0.0f && out > 0.0f && current_rpm > target_rpm * 1.15f) {
      out = 0.0f;
    }

    out = constrain(out, -255.0f, 255.0f);

    current_pwm = out;
    float applied_pwm = rev_motor ? -out : out;
    if (pwm_cb) pwm_cb(this, applied_pwm);
  }
};

MotorController motorLeft, motorRight;

void IRAM_ATTR encoderLeftISR() {
  motorLeft.tickEncoder(digitalRead(cfg.mot_left_enc_gpio_b) == HIGH);
}

void IRAM_ATTR encoderRightISR() {
  motorRight.tickEncoder(digitalRead(cfg.mot_right_enc_gpio_b) == LOW);
}

void setMotorPWM(MotorController *mc, float pwm) {
  bool is_right = (mc == &motorRight);
  const int max_hw_pwm = (1 << cfg.MOT_PWM_BITS) - 1;
  const float scale_to_hw = (float)max_hw_pwm / 255.0f;
  int mag = constrain((int)roundf(fabs(pwm) * scale_to_hw), 0, max_hw_pwm);

  if (!is_right) {
    if (pwm > 0.5f) {
      digitalWrite(cfg.mot_left_drv_gpio_in1, HIGH);
      digitalWrite(cfg.mot_left_drv_gpio_in2, LOW);
      ledcWrite(cfg.MOT_PWM_LEFT_CHANNEL, mag);
    } else if (pwm < -0.5f) {
      digitalWrite(cfg.mot_left_drv_gpio_in1, LOW);
      digitalWrite(cfg.mot_left_drv_gpio_in2, HIGH);
      ledcWrite(cfg.MOT_PWM_LEFT_CHANNEL, mag);
    } else {
      digitalWrite(cfg.mot_left_drv_gpio_in1, LOW);
      digitalWrite(cfg.mot_left_drv_gpio_in2, LOW);
      ledcWrite(cfg.MOT_PWM_LEFT_CHANNEL, 0);
    }
  } else {
    if (pwm > 0.5f) {
      digitalWrite(cfg.mot_right_drv_gpio_in3, HIGH);
      digitalWrite(cfg.mot_right_drv_gpio_in4, LOW);
      ledcWrite(cfg.MOT_PWM_RIGHT_CHANNEL, mag);
    } else if (pwm < -0.5f) {
      digitalWrite(cfg.mot_right_drv_gpio_in3, LOW);
      digitalWrite(cfg.mot_right_drv_gpio_in4, HIGH);
      ledcWrite(cfg.MOT_PWM_RIGHT_CHANNEL, mag);
    } else {
      digitalWrite(cfg.mot_right_drv_gpio_in3, LOW);
      digitalWrite(cfg.mot_right_drv_gpio_in4, LOW);
      ledcWrite(cfg.MOT_PWM_RIGHT_CHANNEL, 0);
    }
  }
}

void setupMotors() {
  setPinMode(cfg.mot_left_drv_gpio_in1, OUTPUT);
  setPinMode(cfg.mot_left_drv_gpio_in2, OUTPUT);
  setPinMode(cfg.mot_right_drv_gpio_in3, OUTPUT);
  setPinMode(cfg.mot_right_drv_gpio_in4, OUTPUT);

  ledcSetup(cfg.MOT_PWM_LEFT_CHANNEL, cfg.MOT_PWM_FREQ, cfg.MOT_PWM_BITS);
  ledcSetup(cfg.MOT_PWM_RIGHT_CHANNEL, cfg.MOT_PWM_FREQ, cfg.MOT_PWM_BITS);
  ledcAttachPin(cfg.mot_left_drv_gpio_ena, cfg.MOT_PWM_LEFT_CHANNEL);
  ledcAttachPin(cfg.mot_right_drv_gpio_enb, cfg.MOT_PWM_RIGHT_CHANNEL);

  setPinDrive(cfg.mot_left_drv_gpio_ena, GPIO_DRIVE_CAP_0);
  setPinDrive(cfg.mot_right_drv_gpio_enb, GPIO_DRIVE_CAP_0);

  motorLeft.setPWMCallback(setMotorPWM);
  motorRight.setPWMCallback(setMotorPWM);
  setMotorPWM(&motorLeft, 0);
  setMotorPWM(&motorRight, 0);

  pinMode(cfg.mot_left_enc_gpio_a, INPUT_PULLUP);
  pinMode(cfg.mot_left_enc_gpio_b, INPUT_PULLUP);
  pinMode(cfg.mot_right_enc_gpio_a, INPUT_PULLUP);
  pinMode(cfg.mot_right_enc_gpio_b, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(cfg.mot_left_enc_gpio_a), encoderLeftISR, RISING);
  attachInterrupt(digitalPinToInterrupt(cfg.mot_right_enc_gpio_a), encoderRightISR, RISING);

  motorLeft.setMaxRPM(cfg.motor_rpm_max);
  motorRight.setMaxRPM(cfg.motor_rpm_max);
  motorLeft.setEncoderTPR(cfg.motor_encoder_tpr);
  motorRight.setEncoderTPR(cfg.motor_encoder_tpr);

  motorLeft.setPIDConfig(cfg.motor_driver_pid_kp, cfg.motor_driver_pid_ki,
    cfg.motor_driver_pid_kd, cfg.motor_driver_pid_period,
    cfg.motor_driver_pid_kpm, cfg.motor_min_pwm);
  motorRight.setPIDConfig(cfg.motor_driver_pid_kp, cfg.motor_driver_pid_ki,
    cfg.motor_driver_pid_kd, cfg.motor_driver_pid_period,
    cfg.motor_driver_pid_kpm, cfg.motor_min_pwm);

  motorLeft.reverseMotor(cfg.mot_left_drv_reverse);
  motorRight.reverseMotor(cfg.mot_right_drv_reverse);
  motorLeft.reverseEncoder(cfg.mot_left_enc_reverse);
  motorRight.reverseEncoder(cfg.mot_right_enc_reverse);
}

void setMotorSpeeds(float rpm_left, float rpm_right) {
  motorLeft.setTargetRPM(rpm_left);
  motorRight.setTargetRPM(rpm_right);
}