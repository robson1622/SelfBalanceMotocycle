#pragma once
#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "AngleSensor.h"
#include "InertialMotor.h"

// Colunas da telemetria (mascara)
#define TM_SPEED 0x01
#define TM_PWM   0x02
#define TM_ANGLE 0x04
#define TM_RATE  0x08
#define TM_ERR   0x10
#define TM_ALL   0x1F

struct TelemetryRecord {
  uint32_t t_us;
  float speed, angle, rate, err;
  int16_t pwm;
  uint8_t mask;
};

enum PidEvent : uint8_t { EVT_ANGLE_LIMIT = 1, EVT_MPU_LOST, EVT_MPU_OK, EVT_CAL_DONE, EVT_STEP_DONE };

/*
 * ControlPID: malha PID do auto-balanceamento, em thread propria no core 0 (run()).
 * A cada 1 ms: pede o angulo ao AngleSensor (fila), espera a resposta, le a velocidade do volante,
 * calcula o PID e escreve o PWM no InertialMotor.
 *   erro = setpoint - angulo
 *   u    = Kp*erro + integral(Ki*erro) + Kd*d(erro)/dt      (derivada via giroscopio: d(erro)/dt = -taxa)
 * Comunicacao: filas (telemetria e eventos para o terminal; pedido/resposta com o AngleSensor) e
 * chamadas diretas thread-safe (parametros e snapshot protegidos por spinlock).
 */
class ControlPID {
 public:
  struct Params {
    float kp, ki, kd, setpoint, umax, angmax, deadband;
    int32_t dir, dmode;     // dir: +1/-1 (polaridade); dmode: 0 = giroscopio, 1 = derivada numerica do erro
  };
  struct Snapshot {
    float angle, rate, err, speed;
    int16_t pwm;
    bool ctrlOn, mpuOk, calibrating;
    uint32_t cycles, overruns, maxDtUs, drops;
  };

  static ControlPID& instance() { static ControlPID p; return p; }

  void begin() {
    Params d = { PID_KP_INIT, PID_KI_INIT, PID_KD_INIT, 0.0f, (float)MOTOR_PWM_MAX, PID_ANGMAX_DEFAULT, 0.0f, 1, 0 };
    p_ = d;
    memset(&snap_, 0, sizeof(snap_));
    telemQ_ = xQueueCreate(PID_TELEMETRY_QUEUE, sizeof(TelemetryRecord));
    evtQ_ = xQueueCreate(8, sizeof(uint8_t));
  }

  // ---------- ajuste dinamico ----------
  void updatePID(float kp, float ki, float kd) {
    portENTER_CRITICAL(&mux_);
    p_.kp = kp; p_.ki = ki; p_.kd = kd;
    portEXIT_CRITICAL(&mux_);
  }
  float getKp() const { return getParams().kp; }
  float getKi() const { return getParams().ki; }
  float getKd() const { return getParams().kd; }

  Params getParams() const {
    portENTER_CRITICAL(&mux_);
    Params c = p_;
    portEXIT_CRITICAL(&mux_);
    return c;
  }
  Snapshot getSnapshot() const {
    portENTER_CRITICAL(&mux_);
    Snapshot c = snap_;
    portEXIT_CRITICAL(&mux_);
    return c;
  }

  void setSetpoint(float v)   { portENTER_CRITICAL(&mux_); p_.setpoint = v; portEXIT_CRITICAL(&mux_); }
  void setUmax(float v)       { portENTER_CRITICAL(&mux_); p_.umax = v; portEXIT_CRITICAL(&mux_); }
  void setAngMax(float v)     { portENTER_CRITICAL(&mux_); p_.angmax = v; portEXIT_CRITICAL(&mux_); }
  void setDeadband(float v)   { portENTER_CRITICAL(&mux_); p_.deadband = v; portEXIT_CRITICAL(&mux_); }
  void setDir(int32_t v)      { portENTER_CRITICAL(&mux_); p_.dir = v; portEXIT_CRITICAL(&mux_); }
  void setDMode(int32_t v)    { portENTER_CRITICAL(&mux_); p_.dmode = v; portEXIT_CRITICAL(&mux_); }

  // ---------- controle / modos ----------
  bool setCtrlOn(bool on) {
    if (on) {
      if (!getSnapshot().mpuOk) return false;
      manualPwm_ = 0; ctrlJustOn_ = true; ctrlOn_ = true;
    } else {
      ctrlOn_ = false; manualPwm_ = 0;
    }
    return true;
  }
  bool isCtrlOn() const { return ctrlOn_; }
  void setManualPwm(int16_t v) { manualPwm_ = v; }          // malha aberta (so com ctrl off)
  void step(int16_t pwm, int32_t ms) { stepPwm_ = pwm; stepMs_ = ms; stepReq_ = true; }
  void stop() { ctrlOn_ = false; manualPwm_ = 0; stopReq_ = true; }
  void clearStats() { clrStats_ = true; drops_ = 0; }

  // ---------- telemetria para o terminal ----------
  void setStream(uint8_t mask, int32_t txdiv) { txdiv_ = txdiv < 1 ? 1 : txdiv; streamMask_ = mask; }
  QueueHandle_t telemetryQueue() const { return telemQ_; }
  QueueHandle_t eventQueue() const { return evtQ_; }

  // ---------- thread (core 0) ----------
  void run() {
    TickType_t xLast = xTaskGetTickCount();
    uint32_t tPrev = micros(), txCount = 0, stepEnd = 0;
    float integ = 0, errPrev = 0, dFilt = 0;
    bool stepActive = false, calPrev = false, okPrev = true;
    int stepPwm = 0;
    uint8_t miss = 0;
    AngleSensor::Sample last = {0, 0, 0.0f, 0.0f, 0, 0};

    for (;;) {
      vTaskDelayUntil(&xLast, PID_PERIOD_TICKS);
      const uint32_t tNow = micros();
      const uint32_t dtUs = tNow - tPrev;
      tPrev = tNow;
      float dt = (float)dtUs * 1e-6f;
      if (dt < 2e-4f || dt > 1e-2f) dt = 1e-3f;

      if (clrStats_) { clrStats_ = false; overruns_ = 0; maxDt_ = 0; cycles_ = 0; }
      cycles_++;
      if (dtUs > 1500) overruns_++;
      if (dtUs > maxDt_) maxDt_ = dtUs;
      if (stopReq_) { stopReq_ = false; stepActive = false; }

      const Params p = getParams();

      // 1) pede o angulo e espera o valor
      AngleSensor::Sample s;
      if (AngleSensor::instance().requestSample(s, 3)) { last = s; miss = 0; }
      else if (miss < 255) miss++;
      const bool sensorOk = (miss < 10) && last.ok;
      const bool calibrating = last.calibrating != 0;
      const float angle = last.angle, rate = last.rate;

      if (sensorOk != okPrev) { evt(sensorOk ? EVT_MPU_OK : EVT_MPU_LOST); okPrev = sensorOk; }
      if (calPrev && !calibrating) evt(EVT_CAL_DONE);
      calPrev = calibrating;

      // 2) velocidade do volante (PCNT)
      InertialMotor::instance().update();
      const float speed = InertialMotor::instance().getSpeed();

      // 3) erro e derivada
      const float err = p.setpoint - angle;
      if (ctrlJustOn_) { ctrlJustOn_ = false; integ = 0; errPrev = err; dFilt = 0; }
      float dterm;
      if (p.dmode == 0) {
        dterm = -rate;                                   // giroscopio (setpoint constante)
      } else {
        const float de = (err - errPrev) / dt;
        dFilt += (dt / (dt + 1.0f / (6.2831853f * 50.0f))) * (de - dFilt);   // LPF 50 Hz
        dterm = dFilt;
      }
      errPrev = err;

      // 4) degrau em malha aberta
      if (stepReq_) {
        stepReq_ = false;
        stepActive = true;
        stepPwm = (int)constrain((int)stepPwm_, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
        stepEnd = tNow + (uint32_t)stepMs_ * 1000UL;
      }
      if (stepActive && (int32_t)(tNow - stepEnd) >= 0) { stepActive = false; evt(EVT_STEP_DONE); }

      // 5) saida
      int cmd = 0;
      if (!sensorOk || calibrating) {
        cmd = 0;
        integ = 0;
        if (!sensorOk) { ctrlOn_ = false; manualPwm_ = 0; stepActive = false; }
      } else if (stepActive) {
        cmd = stepPwm;
      } else if (ctrlOn_) {
        if (fabsf(angle) > p.angmax) {
          ctrlOn_ = false; manualPwm_ = 0; integ = 0; cmd = 0;
          evt(EVT_ANGLE_LIMIT);
        } else {
          float um = p.umax > (float)MOTOR_PWM_MAX ? (float)MOTOR_PWM_MAX : p.umax;
          integ += p.ki * err * dt;
          if (integ > um) integ = um; else if (integ < -um) integ = -um;     // anti-windup
          const float u = (p.kp * err + integ + p.kd * dterm) * (float)p.dir;
          float mag = fabsf(u);
          if (mag < 0.5f) mag = 0.0f; else mag += p.deadband;
          if (mag > um) mag = um;
          cmd = (int)(mag + 0.5f);
          if (u < 0) cmd = -cmd;
        }
      } else {
        integ = 0;
        cmd = constrain((int)manualPwm_, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
      }
      InertialMotor::instance().setPWMValue((int16_t)cmd);

      // 6) snapshot + telemetria
      Snapshot sn;
      sn.angle = angle; sn.rate = rate; sn.err = err; sn.speed = speed; sn.pwm = (int16_t)cmd;
      sn.ctrlOn = ctrlOn_; sn.mpuOk = sensorOk; sn.calibrating = calibrating;
      sn.cycles = cycles_; sn.overruns = overruns_; sn.maxDtUs = maxDt_; sn.drops = drops_;
      portENTER_CRITICAL(&mux_);
      snap_ = sn;
      portEXIT_CRITICAL(&mux_);

      const uint8_t mask = streamMask_;
      if (mask && ++txCount >= (uint32_t)txdiv_) {
        txCount = 0;
        TelemetryRecord r = { tNow, speed, angle, rate, err, (int16_t)cmd, mask };
        if (xQueueSend(telemQ_, &r, 0) != pdTRUE) drops_++;
      }
    }
  }

  ControlPID(const ControlPID&) = delete;
  ControlPID& operator=(const ControlPID&) = delete;

 private:
  ControlPID() {}
  void evt(uint8_t code) { if (evtQ_) xQueueSend(evtQ_, &code, 0); }

  mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
  Params p_;
  Snapshot snap_;
  QueueHandle_t telemQ_ = nullptr, evtQ_ = nullptr;

  volatile bool ctrlOn_ = true, ctrlJustOn_ = false, stopReq_ = false, stepReq_ = false, clrStats_ = false;
  volatile int32_t manualPwm_ = 0, stepPwm_ = 0, stepMs_ = 0;
  volatile uint8_t streamMask_ = 0;
  volatile int32_t txdiv_ = 1;
  volatile uint32_t cycles_ = 0, overruns_ = 0, maxDt_ = 0, drops_ = 0;
};
