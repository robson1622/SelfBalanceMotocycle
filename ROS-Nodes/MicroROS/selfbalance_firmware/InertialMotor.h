#pragma once
#include <Arduino.h>
#include "Motor.h"
#include "config.h"

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #include "driver/pulse_cnt.h"
#else
  #include "driver/pcnt.h"
#endif

/*
 * Volante de inercia (reaction wheel): motor + SpeedSensor (contagem de pulsos por PCNT em hardware).
 * A velocidade e atualizada por update(), chamado pela thread do ControlPID a cada ciclo (1 kHz);
 * getSpeed() devolve o ultimo valor (RPM com sinal) e pode ser lido de qualquer core.
 */
class InertialMotor : public Motor {
 public:
  class SpeedSensor {
   public:
    enum { RING = 512 };

    void begin() {
      pinMode(PIN_PHOTO, INPUT_PULLUP);
      pcntSetup();
      head_ = 0; tail_ = 0;
      ringT_[0] = micros();
      ringN_[0] = 0;
      total_ = 0; lastRaw_ = 0;
      speed_ = 0; dir_ = 1;
    }

    // Chamar a cada ciclo de controle. pwmCmd = ultimo PWM aplicado (define o sinal da velocidade).
    void update(int16_t pwmCmd) {
      const uint32_t now = micros();
      int c = pcntRead();
      int dp = c - lastRaw_;
      if (dp < 0) dp = 0;
      lastRaw_ = c;
      if (c > 16000) { pcntClear(); lastRaw_ = 0; }   // evita estourar o contador (pode perder 1 pulso raro)
      total_ += (uint32_t)dp;

      head_ = (uint16_t)((head_ + 1) & (RING - 1));
      ringT_[head_] = now;
      ringN_[head_] = total_;
      if (head_ == tail_) tail_ = (uint16_t)((tail_ + 1) & (RING - 1));   // anel cheio

      // janela deslizante por tempo: tail = amostra mais nova com idade >= janela
      const uint32_t winUs = (uint32_t)windowMs_ * 1000UL;
      while (tail_ != head_) {
        const uint16_t nxt = (uint16_t)((tail_ + 1) & (RING - 1));
        if ((uint32_t)(now - ringT_[nxt]) >= winUs) tail_ = nxt; else break;
      }
      const uint32_t dtUs = now - ringT_[tail_];
      if (dtUs < 1000) return;                         // ainda sem janela util

      const uint32_t dn = total_ - ringN_[tail_];
      const float ppr = (float)(ppr_ < 1 ? 1 : ppr_);
      const float rpmAbs = ((float)dn * 60000000.0f / (float)dtUs) / ppr;
      // Com um unico photoswitch nao ha sentido de giro: o sinal vem do PWM comandado e so troca
      // quando o volante esta parado (sem pulsos na janela), isto e, passa por zero ao inverter.
      if (dn == 0 && pwmCmd != 0) dir_ = (pwmCmd > 0) ? 1 : -1;
      speed_ = (float)dir_ * rpmAbs;
    }

    float getSpeed() const { return speed_; }                     // RPM com sinal
    int8_t getDirection() const { return dir_; }

    void setPulsesPerRev(int32_t n) { if (n >= 1) ppr_ = n; }
    int32_t getPulsesPerRev() const { return ppr_; }
    void setWindowMs(int32_t ms) { if (ms < 1) ms = 1; if (ms > 250) ms = 250; windowMs_ = ms; }
    int32_t getWindowMs() const { return windowMs_; }

   private:
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    pcnt_unit_handle_t unit_ = nullptr;
    void pcntSetup() {
      pcnt_unit_config_t ucfg = {};
      ucfg.low_limit = -32000;
      ucfg.high_limit = 32000;
      ESP_ERROR_CHECK(pcnt_new_unit(&ucfg, &unit_));
      pcnt_glitch_filter_config_t fcfg = {};
      fcfg.max_glitch_ns = SPEED_GLITCH_NS;
      ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(unit_, &fcfg));
      pcnt_chan_config_t ccfg = {};
      ccfg.edge_gpio_num = PIN_PHOTO;
      ccfg.level_gpio_num = -1;
      pcnt_channel_handle_t ch = nullptr;
      ESP_ERROR_CHECK(pcnt_new_channel(unit_, &ccfg, &ch));
  #if SPEED_BOTH_EDGES
      pcnt_channel_set_edge_action(ch, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  #else
      pcnt_channel_set_edge_action(ch, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD);
  #endif
      ESP_ERROR_CHECK(pcnt_unit_enable(unit_));
      ESP_ERROR_CHECK(pcnt_unit_clear_count(unit_));
      ESP_ERROR_CHECK(pcnt_unit_start(unit_));
    }
    int  pcntRead()  { int c = 0; pcnt_unit_get_count(unit_, &c); return c; }
    void pcntClear() { pcnt_unit_clear_count(unit_); }
#else
    void pcntSetup() {
      pcnt_config_t cfg = {};
      cfg.pulse_gpio_num = PIN_PHOTO;
      cfg.ctrl_gpio_num  = PCNT_PIN_NOT_USED;
      cfg.channel        = PCNT_CHANNEL_0;
      cfg.unit           = PCNT_UNIT_0;
      cfg.pos_mode       = PCNT_COUNT_INC;
      cfg.neg_mode       = SPEED_BOTH_EDGES ? PCNT_COUNT_INC : PCNT_COUNT_DIS;
      cfg.lctrl_mode     = PCNT_MODE_KEEP;
      cfg.hctrl_mode     = PCNT_MODE_KEEP;
      cfg.counter_h_lim  = 32000;
      cfg.counter_l_lim  = -32000;
      pcnt_unit_config(&cfg);
      pcnt_set_filter_value(PCNT_UNIT_0, (uint16_t)(SPEED_GLITCH_NS * 80UL / 1000UL));   // ciclos de APB (80 MHz)
      pcnt_filter_enable(PCNT_UNIT_0);
      pcnt_counter_pause(PCNT_UNIT_0);
      pcnt_counter_clear(PCNT_UNIT_0);
      pcnt_counter_resume(PCNT_UNIT_0);
    }
    int  pcntRead()  { int16_t c = 0; pcnt_get_counter_value(PCNT_UNIT_0, &c); return c; }
    void pcntClear() { pcnt_counter_clear(PCNT_UNIT_0); }
#endif

    uint32_t ringT_[RING];
    uint32_t ringN_[RING];
    uint16_t head_ = 0, tail_ = 0;
    uint32_t total_ = 0;
    int lastRaw_ = 0;
    volatile float speed_ = 0;
    volatile int8_t dir_ = 1;
    volatile int32_t ppr_ = SPEED_PULSES_PER_REV_DEFAULT;
    volatile int32_t windowMs_ = SPEED_WINDOW_MS_DEFAULT;
  };

  static InertialMotor& instance() { static InertialMotor m; return m; }
  const char* name() const override { return "InertialMotor"; }

  void begin() override {
    Motor::begin();
    speed_.begin();
  }

  void update() { speed_.update(getPWMValue()); }     // 1x por ciclo de controle
  float getSpeed() const { return speed_.getSpeed(); }
  SpeedSensor& speedSensor() { return speed_; }

  InertialMotor(const InertialMotor&) = delete;
  InertialMotor& operator=(const InertialMotor&) = delete;

 private:
  InertialMotor() : Motor(PIN_INERTIAL_IN1, PIN_INERTIAL_IN2) {}
  SpeedSensor speed_;
};
