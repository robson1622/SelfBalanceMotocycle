#pragma once
#include <Arduino.h>
#include "config.h"
#include "Motor.h"   // pwmAttach / pwmDuty

/*
 * Servo do guidao (GPIO5). setPosition(0..255) mapeia para 20..140 graus:
 *   0 -> 20 graus, 255 -> 140 graus. O valor e sempre limitado a esse intervalo.
 */
class Servo {
 public:
  static Servo& instance() { static Servo s; return s; }

  void begin() {
    pwmAttach(PIN_SERVO, SERVO_PWM_CHANNEL, SERVO_PWM_FREQ, SERVO_PWM_RES);
    ready_ = true;
    setPosition(SERVO_CENTER_VALUE);
  }

  void setPosition(uint8_t value) {
    pos_ = value;
    if (!ready_) return;
    const float deg = SERVO_ANGLE_MIN + (float)value * (SERVO_ANGLE_MAX - SERVO_ANGLE_MIN) / 255.0f;
    const float duty = SERVO_DUTY_MIN + (deg / 180.0f) * (float)(SERVO_DUTY_MAX - SERVO_DUTY_MIN);
    pwmDuty(PIN_SERVO, SERVO_PWM_CHANNEL, (uint32_t)(duty + 0.5f));
  }

  uint8_t getPosition() const { return pos_; }
  float getAngleDeg() const { return SERVO_ANGLE_MIN + (float)pos_ * (SERVO_ANGLE_MAX - SERVO_ANGLE_MIN) / 255.0f; }

  Servo(const Servo&) = delete;
  Servo& operator=(const Servo&) = delete;

 private:
  Servo() {}
  volatile uint8_t pos_ = SERVO_CENTER_VALUE;
  bool ready_ = false;
};
