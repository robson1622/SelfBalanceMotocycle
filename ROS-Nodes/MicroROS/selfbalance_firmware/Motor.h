#pragma once
#include <Arduino.h>
#include "config.h"

// ---- PWM por LEDC, compativel com ESP32 Arduino core 2.x e 3.x ----
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  inline void pwmAttach(uint8_t pin, uint8_t ch, uint32_t freq, uint8_t res) { (void)ch; ledcAttach(pin, freq, res); }
  inline void pwmDuty(uint8_t pin, uint8_t ch, uint32_t duty)               { (void)ch; ledcWrite(pin, duty); }
#else
  inline void pwmAttach(uint8_t pin, uint8_t ch, uint32_t freq, uint8_t res) { ledcSetup(ch, freq, res); ledcAttachPin(pin, ch); }
  inline void pwmDuty(uint8_t pin, uint8_t ch, uint32_t duty)               { (void)pin; ledcWrite(ch, duty); }
#endif

/*
 * Motor: classe abstrata. Recebe os pinos IN1/IN2 da ponte H e converte um valor assinado
 * (-1023..1023) em direcao + velocidade (PWM de 25 kHz, 10 bits).
 *   valor > 0 : PWM em IN1, IN2 = 0
 *   valor < 0 : PWM em IN2, IN1 = 0
 *   valor = 0 : os dois em 0 (roda livre)
 */
class Motor {
 public:
  Motor(uint8_t in1, uint8_t in2) : in1_(in1), in2_(in2) {}
  virtual ~Motor() {}

  virtual const char* name() const = 0;          // o que torna a classe abstrata

  virtual void begin() {
    uint8_t &next = nextChannel();
    ch1_ = next;
    ch2_ = next + 1;
    next += 2;
    pwmAttach(in1_, ch1_, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
    pwmAttach(in2_, ch2_, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
    ready_ = true;
    setPWMValue(0);
  }

  void setPWMValue(int16_t value) {
    if (value > MOTOR_PWM_MAX)  value = MOTOR_PWM_MAX;
    if (value < -MOTOR_PWM_MAX) value = -MOTOR_PWM_MAX;
    pwm_ = value;
    if (!ready_) return;
    // escreve primeiro o lado que vai a zero (nunca os dois lados ativos)
    if (value > 0) {
      pwmDuty(in2_, ch2_, 0);
      pwmDuty(in1_, ch1_, (uint32_t)value);
    } else if (value < 0) {
      pwmDuty(in1_, ch1_, 0);
      pwmDuty(in2_, ch2_, (uint32_t)(-value));
    } else {
      pwmDuty(in1_, ch1_, 0);
      pwmDuty(in2_, ch2_, 0);
    }
  }

  int16_t getPWMValue() const { return pwm_; }

 protected:
  uint8_t in1_, in2_;
  uint8_t ch1_ = 0, ch2_ = 0;
  bool ready_ = false;
  volatile int16_t pwm_ = 0;

 private:
  static uint8_t& nextChannel() { static uint8_t n = 0; return n; }   // canais LEDC 0,1 / 2,3
};
