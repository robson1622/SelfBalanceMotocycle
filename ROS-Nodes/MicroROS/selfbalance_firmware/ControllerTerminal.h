#pragma once
#include <Arduino.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "config.h"
#include "ControlPID.h"
#include "AngleSensor.h"
#include "InertialMotor.h"
#include "MoveMotor.h"
#include "Servo.h"
#include "Display.h"

/*
 * ControllerTerminal: terminal serial (UART) para debug e sintonia. Roda no core 0 (run() e chamado
 * periodicamente por Loop0) e pode operar em modo stream: a thread do ControlPID enfileira uma
 * amostra por ciclo (1 kHz) e o terminal a envia em lote.
 *
 * Protocolo (uma linha por mensagem):
 *   D,<t_us>,<colunas visiveis>   dado; colunas conforme o ultimo #COLS
 *   #COLS,t_us,speed_rpm,...      cabecalho (reenviado ao mudar as colunas)
 *   #OK / #ERR / #INFO / #HELP    respostas;  #EVT,...  eventos
 */
class ControllerTerminal {
 public:
  static ControllerTerminal& instance() { static ControllerTerminal t; return t; }

  void begin(Stream &port) {
    port_ = &port;
    reply("#BOOT selfbalance_firmware (digite help)");
  }

  void run() {
    if (!port_) return;
    drainTelemetry();
    drainEvents();
    readInput();
  }

  ControllerTerminal(const ControllerTerminal&) = delete;
  ControllerTerminal& operator=(const ControllerTerminal&) = delete;

 private:
  ControllerTerminal() {}

  Stream *port_ = nullptr;
  uint8_t mask_ = 0;
  int32_t txdiv_ = 1;
  uint8_t lastMask_ = 0xFF;
  char outBuf_[2048];
  char line_[96];
  size_t ll_ = 0;

  void reply(const char *fmt, ...) {
    char b[200];
    va_list ap; va_start(ap, fmt);
    int n = vsnprintf(b, sizeof(b) - 1, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n > (int)sizeof(b) - 2) n = (int)sizeof(b) - 2;
    b[n++] = '\n';
    port_->write((const uint8_t *)b, (size_t)n);
  }

  static bool parseNum(const char *s, float &out) {
    char *e = nullptr;
    out = strtof(s, &e);
    return e != s && *e == '\0';
  }

  static uint8_t argMask(const char *a) {
    if (!a) return 0;
    if (!strcmp(a, "speed")) return TM_SPEED;
    if (!strcmp(a, "pwm"))   return TM_PWM;
    if (!strcmp(a, "angle")) return TM_ANGLE;
    if (!strcmp(a, "rate"))  return TM_RATE;
    if (!strcmp(a, "err"))   return TM_ERR;
    if (!strcmp(a, "all"))   return TM_ALL;
    return 0;
  }

  static int writeHeader(char *o, size_t n, uint8_t m) {
    int l = snprintf(o, n, "#COLS,t_us");
    if (m & TM_SPEED) l += snprintf(o + l, n - l, ",speed_rpm");
    if (m & TM_PWM)   l += snprintf(o + l, n - l, ",pwm");
    if (m & TM_ANGLE) l += snprintf(o + l, n - l, ",angle_deg");
    if (m & TM_RATE)  l += snprintf(o + l, n - l, ",rate_dps");
    if (m & TM_ERR)   l += snprintf(o + l, n - l, ",err_deg");
    o[l++] = '\n';
    return l;
  }

  static int fmtRec(char *o, size_t n, const TelemetryRecord &r) {
    int l = snprintf(o, n, "D,%lu", (unsigned long)r.t_us);
    if (r.mask & TM_SPEED) l += snprintf(o + l, n - l, ",%.1f", (double)r.speed);
    if (r.mask & TM_PWM)   l += snprintf(o + l, n - l, ",%d", (int)r.pwm);
    if (r.mask & TM_ANGLE) l += snprintf(o + l, n - l, ",%.3f", (double)r.angle);
    if (r.mask & TM_RATE)  l += snprintf(o + l, n - l, ",%.2f", (double)r.rate);
    if (r.mask & TM_ERR)   l += snprintf(o + l, n - l, ",%.3f", (double)r.err);
    o[l++] = '\n';
    return l;
  }

  void drainTelemetry() {
    QueueHandle_t q = ControlPID::instance().telemetryQueue();
    if (!q) return;
    TelemetryRecord r;
    size_t olen = 0;
    int n = 0;
    while (n < 200 && xQueueReceive(q, &r, 0) == pdTRUE) {
      n++;
      if (olen + 200 > sizeof(outBuf_)) { port_->write((const uint8_t *)outBuf_, olen); olen = 0; }
      if (r.mask != lastMask_) { olen += writeHeader(outBuf_ + olen, sizeof(outBuf_) - olen, r.mask); lastMask_ = r.mask; }
      olen += fmtRec(outBuf_ + olen, sizeof(outBuf_) - olen, r);
    }
    if (olen) port_->write((const uint8_t *)outBuf_, olen);
  }

  void drainEvents() {
    QueueHandle_t q = ControlPID::instance().eventQueue();
    if (!q) return;
    uint8_t e;
    while (xQueueReceive(q, &e, 0) == pdTRUE) {
      const ControlPID::Snapshot s = ControlPID::instance().getSnapshot();
      switch (e) {
        case EVT_ANGLE_LIMIT: reply("#EVT,angle_limit,ctrl=off,angle=%.2f", (double)s.angle); break;
        case EVT_MPU_LOST:    reply("#EVT,mpu_lost,ctrl=off"); break;
        case EVT_MPU_OK:      reply("#EVT,mpu_ok"); break;
        case EVT_CAL_DONE:    reply("#EVT,cal_done,gyro_bias=%.4f", (double)AngleSensor::instance().getGyroBias()); break;
        case EVT_STEP_DONE:   reply("#EVT,step_done"); break;
      }
    }
  }

  void readInput() {
    while (port_->available()) {
      int ch = port_->read();
      if (ch == '\n' || ch == '\r') {
        if (ll_) { line_[ll_] = '\0'; handleCommand(line_); ll_ = 0; }
      } else if (ll_ < sizeof(line_) - 1) {
        line_[ll_++] = (char)ch;
      }
    }
  }

  void printHelp() {
    reply("#HELP show|hide speed|pwm|angle|rate|err|all   (colunas da telemetria)");
    reply("#HELP set setpoint <graus> | kp|ki|kd <v> | pprev <n>");
    reply("#HELP set pwm <-1023..1023>   (malha aberta, so com ctrl off)");
    reply("#HELP set umax|angmax|deadband|alpha|dmode|dir|spdwin|txdiv <v>");
    reply("#HELP ctrl on|off | stop | cal | step <pwm> <ms>");
    reply("#HELP servo <0..255> | trac <-1023..1023> | screen balance|control|debug");
    reply("#HELP status | clear | help");
  }

  void printStatus() {
    const ControlPID::Params p = ControlPID::instance().getParams();
    const ControlPID::Snapshot s = ControlPID::instance().getSnapshot();
    InertialMotor::SpeedSensor &sp = InertialMotor::instance().speedSensor();
    reply("#INFO ctrl=%d kp=%g ki=%g kd=%g setpoint=%g dir=%d dmode=%d alpha=%g", (int)s.ctrlOn, (double)p.kp, (double)p.ki,
          (double)p.kd, (double)p.setpoint, (int)p.dir, (int)p.dmode, (double)AngleSensor::instance().getAlpha());
    reply("#INFO pprev=%d spdwin=%d txdiv=%d umax=%g angmax=%g deadband=%g", (int)sp.getPulsesPerRev(), (int)sp.getWindowMs(),
          (int)txdiv_, (double)p.umax, (double)p.angmax, (double)p.deadband);
    reply("#INFO mask=%u mpu=%d cal=%d gyro_bias=%.3f angle=%.3f speed=%.1f pwm=%d", (unsigned)mask_, (int)s.mpuOk,
          (int)s.calibrating, (double)AngleSensor::instance().getGyroBias(), (double)s.angle, (double)s.speed, (int)s.pwm);
    reply("#INFO servo=%u trac_pwm=%d screen=%u", (unsigned)Servo::instance().getPosition(),
          (int)MoveMotor::instance().getPWMValue(), (unsigned)Display::instance().getScreen());
    reply("#INFO cycles=%lu overruns=%lu max_dt_us=%lu tx_drops=%lu", (unsigned long)s.cycles, (unsigned long)s.overruns,
          (unsigned long)s.maxDtUs, (unsigned long)s.drops);
  }

  void handleCommand(char *line) {
    ControlPID &pid = ControlPID::instance();
    for (char *p = line; *p; ++p) *p = (char)tolower((unsigned char)*p);
    char *save = nullptr;
    char *cmd = strtok_r(line, " \t", &save);
    if (!cmd) return;
    char *a1 = strtok_r(nullptr, " \t", &save);
    char *a2 = strtok_r(nullptr, " \t", &save);

    if (!strcmp(cmd, "show") || !strcmp(cmd, "hide")) {
      const uint8_t m = argMask(a1);
      if (!m) { reply("#ERR uso: %s speed|pwm|angle|rate|err|all", cmd); return; }
      if (cmd[0] == 's') mask_ |= m; else mask_ &= (uint8_t)~m;
      pid.setStream(mask_, txdiv_);
      lastMask_ = 0xFF;                                   // forca reenvio do cabecalho
      reply("#OK mask=%u", (unsigned)mask_);

    } else if (!strcmp(cmd, "set")) {
      float v;
      if (!a1 || !a2) { reply("#ERR uso: set <nome> <valor>"); return; }
      if (!parseNum(a2, v)) { reply("#ERR numero invalido: %s", a2); return; }

      if (!strcmp(a1, "kp"))      { pid.updatePID(v, pid.getKi(), pid.getKd()); reply("#OK kp=%g", (double)v); }
      else if (!strcmp(a1, "ki")) { pid.updatePID(pid.getKp(), v, pid.getKd()); reply("#OK ki=%g", (double)v); }
      else if (!strcmp(a1, "kd")) { pid.updatePID(pid.getKp(), pid.getKi(), v); reply("#OK kd=%g", (double)v); }
      else if (!strcmp(a1, "setpoint") || !strcmp(a1, "sp")) { pid.setSetpoint(v); reply("#OK setpoint=%g", (double)v); }
      else if (!strcmp(a1, "pprev")) {
        if (v < 1 || v > 1000000) { reply("#ERR pprev 1..1000000"); return; }
        InertialMotor::instance().speedSensor().setPulsesPerRev((int32_t)v);
        reply("#OK pprev=%d", (int)v);
      }
      else if (!strcmp(a1, "pwm")) {
        if (pid.isCtrlOn()) { reply("#ERR desligue o controle antes (ctrl off)"); return; }
        if (v < -MOTOR_PWM_MAX || v > MOTOR_PWM_MAX) { reply("#ERR pwm -1023..1023"); return; }
        pid.setManualPwm((int16_t)v); reply("#OK pwm=%d", (int)v);
      }
      else if (!strcmp(a1, "umax"))     { if (v < 0 || v > MOTOR_PWM_MAX) { reply("#ERR umax 0..1023"); return; } pid.setUmax(v); reply("#OK umax=%g", (double)v); }
      else if (!strcmp(a1, "angmax"))   { if (v < 1 || v > 90) { reply("#ERR angmax 1..90"); return; } pid.setAngMax(v); reply("#OK angmax=%g", (double)v); }
      else if (!strcmp(a1, "deadband")) { if (v < 0 || v > 500) { reply("#ERR deadband 0..500"); return; } pid.setDeadband(v); reply("#OK deadband=%g", (double)v); }
      else if (!strcmp(a1, "alpha"))    { if (v < 0 || v > 1) { reply("#ERR alpha 0..1"); return; } AngleSensor::instance().setAlpha(v); reply("#OK alpha=%g", (double)v); }
      else if (!strcmp(a1, "dmode"))    { if (v != 0 && v != 1) { reply("#ERR dmode 0|1"); return; } pid.setDMode((int32_t)v); reply("#OK dmode=%d", (int)v); }
      else if (!strcmp(a1, "dir"))      { if (v != 1 && v != -1) { reply("#ERR dir 1|-1"); return; } pid.setDir((int32_t)v); reply("#OK dir=%d", (int)v); }
      else if (!strcmp(a1, "spdwin"))   { if (v < 1 || v > 250) { reply("#ERR spdwin 1..250 (ms)"); return; } InertialMotor::instance().speedSensor().setWindowMs((int32_t)v); reply("#OK spdwin=%d", (int)v); }
      else if (!strcmp(a1, "txdiv"))    { if (v < 1 || v > 1000) { reply("#ERR txdiv 1..1000"); return; } txdiv_ = (int32_t)v; pid.setStream(mask_, txdiv_); reply("#OK txdiv=%d", (int)txdiv_); }
      else reply("#ERR parametro desconhecido: %s", a1);

    } else if (!strcmp(cmd, "ctrl")) {
      if (a1 && !strcmp(a1, "on")) {
        if (!pid.setCtrlOn(true)) { reply("#ERR MPU indisponivel"); return; }
        reply("#OK ctrl=on");
      } else if (a1 && !strcmp(a1, "off")) {
        pid.setCtrlOn(false);
        reply("#OK ctrl=off");
      } else reply("#ERR uso: ctrl on|off");

    } else if (!strcmp(cmd, "stop")) {
      pid.stop();
      MoveMotor::instance().setPWMValue(0);
      reply("#OK stop");

    } else if (!strcmp(cmd, "cal")) {
      if (pid.isCtrlOn()) { reply("#ERR desligue o controle antes (ctrl off)"); return; }
      AngleSensor::instance().requestCalibration();
      reply("#OK calibrando giro por 1 s (mantenha a moto parada)");

    } else if (!strcmp(cmd, "step")) {
      float pw, ms;
      if (!a1 || !a2 || !parseNum(a1, pw) || !parseNum(a2, ms)) { reply("#ERR uso: step <pwm> <ms>"); return; }
      if (pid.isCtrlOn()) { reply("#ERR desligue o controle antes (ctrl off)"); return; }
      if (pw < -MOTOR_PWM_MAX || pw > MOTOR_PWM_MAX || ms < 1 || ms > 60000) { reply("#ERR pwm -1023..1023, ms 1..60000"); return; }
      pid.step((int16_t)pw, (int32_t)ms);
      reply("#OK step pwm=%d ms=%d", (int)pw, (int)ms);

    } else if (!strcmp(cmd, "servo")) {
      float v;
      if (!a1 || !parseNum(a1, v) || v < 0 || v > 255) { reply("#ERR uso: servo <0..255>"); return; }
      Servo::instance().setPosition((uint8_t)v);
      reply("#OK servo=%d", (int)v);

    } else if (!strcmp(cmd, "trac")) {
      float v;
      if (!a1 || !parseNum(a1, v) || v < -MOTOR_PWM_MAX || v > MOTOR_PWM_MAX) { reply("#ERR uso: trac <-1023..1023>"); return; }
      MoveMotor::instance().setPWMValue((int16_t)v);
      reply("#OK trac=%d", (int)v);

    } else if (!strcmp(cmd, "screen")) {
      if (a1 && !strcmp(a1, "balance"))      Display::instance().setScreen(BALANCE_SCREEN);
      else if (a1 && !strcmp(a1, "control")) Display::instance().setScreen(CONTROL_SCREEN);
      else if (a1 && !strcmp(a1, "debug"))   Display::instance().setScreen(DEBUG_SCREEN);
      else { reply("#ERR uso: screen balance|control|debug"); return; }
      reply("#OK screen=%s", a1);

    } else if (!strcmp(cmd, "status")) {
      printStatus();
    } else if (!strcmp(cmd, "clear")) {
      pid.clearStats(); reply("#OK estatisticas zeradas");
    } else if (!strcmp(cmd, "help")) {
      printHelp();
    } else {
      reply("#ERR comando desconhecido: %s (digite help)", cmd);
    }
  }
};
