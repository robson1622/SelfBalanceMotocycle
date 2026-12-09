#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "config.h"

/*
 * AngleSensor: MPU6050 por registradores diretos, mesmo barramento I2C do display (400 kHz).
 * Mede o angulo do eixo X com a gravidade (filtro complementar acelerometro + giroscopio).
 *
 * Quem fala I2C: SOMENTE a task rapida do core 1 (Loop1Fast), que alterna entre atender pedidos
 * do ControlPID (serviceOnce) e enviar pedacos do display. O ControlPID (core 0) pede a amostra
 * por fila (requestSample) e espera a resposta; um par de filas de 1 posicao, com numero de
 * sequencia para descartar respostas atrasadas.
 */
class AngleSensor {
 public:
  struct Sample {
    uint32_t seq;
    uint32_t t_us;
    float angle;          // graus
    float rate;           // graus/s (ja sem bias)
    uint8_t ok;           // MPU respondendo
    uint8_t calibrating;  // calibracao do giro em andamento
  };

  static AngleSensor& instance() { static AngleSensor s; return s; }

  // Wire.begin()/setClock() ja feitos pelo Manager.
  bool begin() {
    reqQ_  = xQueueCreate(1, sizeof(uint32_t));
    respQ_ = xQueueCreate(1, sizeof(Sample));
    mpuOk_ = mpuInit();
    tPrev_ = micros();
    return mpuOk_;
  }

  // ---- lado do ControlPID (core 0) ----
  bool requestSample(Sample &out, uint32_t timeoutMs) {
    if (!reqQ_ || !respQ_) return false;
    const uint32_t seq = ++seq_;
    xQueueOverwrite(reqQ_, &seq);
    const TickType_t start = xTaskGetTickCount();
    const TickType_t tmo = pdMS_TO_TICKS(timeoutMs);
    for (;;) {
      const TickType_t elapsed = xTaskGetTickCount() - start;
      if (elapsed >= tmo) return false;
      Sample s;
      if (xQueueReceive(respQ_, &s, tmo - elapsed) != pdTRUE) return false;
      if (s.seq == seq) { out = s; return true; }      // descarta respostas de pedidos antigos
    }
  }

  // ---- lado da task rapida (core 1) ----
  bool serviceOnce(TickType_t wait) {
    uint32_t seq;
    if (xQueueReceive(reqQ_, &seq, wait) != pdTRUE) return false;
    const bool ok = update();
    Sample s;
    s.seq = seq;
    s.t_us = micros();
    s.angle = angle_;
    s.rate = rate_;
    s.ok = mpuOk_ ? 1 : 0;
    s.calibrating = calActive_ ? 1 : 0;
    (void)ok;
    xQueueOverwrite(respQ_, &s);
    return true;
  }

  // Le o MPU e atualiza angulo/taxa. Retorna false se a leitura falhou.
  bool update() {
    const uint32_t now = micros();
    float dt = (float)(now - tPrev_) * 1e-6f;
    tPrev_ = now;
    if (dt < 2e-4f || dt > 1e-2f) dt = 1e-3f;

    if (calReq_) { calReq_ = false; calActive_ = true; calN_ = 0; calSum_ = 0; }

    if (!mpuOk_) {                                     // tenta recuperar a cada MPU_RETRY_MS
      if (now - tRetry_ > (uint32_t)MPU_RETRY_MS * 1000UL) {
        tRetry_ = now;
        if (mpuInit()) { mpuOk_ = true; failCnt_ = 0; angleInit_ = false; }
      }
      return false;
    }

    int16_t rax, ray, raz, rgx;
    if (!mpuRead(rax, ray, raz, rgx)) {
      errCnt_++;
      if (++failCnt_ >= MPU_FAILS_BEFORE_LOST) mpuOk_ = false;
      return false;
    }
    failCnt_ = 0;
    okCnt_++;

    const float gRaw = (float)rgx / 65.5f;             // graus/s (+-500 deg/s)
    const float aAcc = atan2f((float)ray, sqrtf((float)rax * (float)rax + (float)raz * (float)raz)) * RAD2DEG_F;
    rate_ = (gRaw - gyroBias_) * GYRO_SIGN;

    if (calActive_) {
      calSum_ += gRaw;
      if (++calN_ >= GYRO_CAL_SAMPLES) {
        gyroBias_ = (float)(calSum_ / calN_);
        calActive_ = false;
      }
    }

    if (!angleInit_) { angle_ = aAcc; angleInit_ = true; }
    else { const float a = alpha_; angle_ = a * (angle_ + rate_ * dt) + (1.0f - a) * aAcc; }
    return true;
  }

  // ---- leitura de qualquer core ----
  float getAngle() const { return angle_; }
  float getRate() const { return rate_; }
  bool isOk() const { return mpuOk_; }
  bool isCalibrating() const { return calActive_; }
  float getGyroBias() const { return gyroBias_; }
  uint32_t okCount() const { return okCnt_; }
  uint32_t errCount() const { return errCnt_; }

  void requestCalibration() { calReq_ = true; }        // moto parada por ~1 s
  void setAlpha(float a) { if (a < 0.0f) a = 0.0f; if (a > 1.0f) a = 1.0f; alpha_ = a; }
  float getAlpha() const { return alpha_; }

  AngleSensor(const AngleSensor&) = delete;
  AngleSensor& operator=(const AngleSensor&) = delete;

 private:
  AngleSensor() {}

  bool mpuWriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(mpuAddr_);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
  }

  bool mpuReadReg(uint8_t addr, uint8_t reg, uint8_t &val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(addr, (uint8_t)1) != 1) return false;
    val = Wire.read();
    return true;
  }

  bool mpuInit() {
    const uint8_t cand[2] = {0x68, 0x69};
    bool found = false;
    for (int i = 0; i < 2; i++) {
      uint8_t who;
      if (mpuReadReg(cand[i], 0x75, who)) { mpuAddr_ = cand[i]; found = true; break; }
    }
    if (!found) return false;
    if (!mpuWriteReg(0x6B, 0x80)) return false;        // reset
    delay(100);
    if (!mpuWriteReg(0x6B, 0x01)) return false;        // acorda, clock = PLL do giro X
    delay(10);
    if (!mpuWriteReg(0x19, 0x00)) return false;        // SMPLRT_DIV = 0 -> 1 kHz com DLPF ligado
    if (!mpuWriteReg(0x1A, MPU_DLPF_CFG)) return false;
    if (!mpuWriteReg(0x1B, 0x08)) return false;        // giro +-500 deg/s
    if (!mpuWriteReg(0x1C, 0x08)) return false;        // acel +-4 g
    return true;
  }

  // ax, ay, az, (temp ignorada) e gx numa unica transacao de 10 bytes (~0,3 ms a 400 kHz)
  bool mpuRead(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx) {
    Wire.beginTransmission(mpuAddr_);
    Wire.write((uint8_t)0x3B);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)mpuAddr_, (uint8_t)10) != 10) return false;
    uint8_t d[10];
    for (int i = 0; i < 10; i++) d[i] = Wire.read();
    ax = (int16_t)((d[0] << 8) | d[1]);
    ay = (int16_t)((d[2] << 8) | d[3]);
    az = (int16_t)((d[4] << 8) | d[5]);
    gx = (int16_t)((d[8] << 8) | d[9]);
    return true;
  }

  QueueHandle_t reqQ_ = nullptr, respQ_ = nullptr;
  volatile uint32_t seq_ = 0;

  uint8_t mpuAddr_ = 0x68;
  volatile bool mpuOk_ = false;
  volatile float angle_ = 0, rate_ = 0, gyroBias_ = 0;
  volatile float alpha_ = ANGLE_ALPHA_DEFAULT;
  bool angleInit_ = false;
  uint8_t failCnt_ = 0;
  uint32_t tPrev_ = 0, tRetry_ = 0;
  volatile uint32_t okCnt_ = 0, errCnt_ = 0;

  volatile bool calReq_ = false, calActive_ = false;
  uint16_t calN_ = 0;
  double calSum_ = 0;
};
