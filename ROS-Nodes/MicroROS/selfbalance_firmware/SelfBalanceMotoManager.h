#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <math.h>
#include <string>
#include <vector>
#include <micro_ros_arduino.h>
#include <rmw_microros/rmw_microros.h>

#include "config.h"
#include "Servo.h"
#include "MoveMotor.h"
#include "InertialMotor.h"
#include "AngleSensor.h"
#include "Display.h"
#include "ControlPID.h"
#include "ControllerTerminal.h"
#include "BalanceNode.h"
#include "ControlNode.h"

/*
 * SelfBalanceMotoManager: junta tudo. E o unico objeto criado na main.
 *
 * Distribuicao por core:
 *   Core 0: ControlPID::run()    (thread, 1 kHz)         -> pidTask
 *           Loop0()              (ControllerTerminal)    -> terminalTask
 *   Core 1: Loop1Fast()          (MPU + pedacos do OLED) -> fastTask, alta prioridade
 *           Loop1()              (display 24 Hz, micro-ROS, deadman) -> loop() do Arduino
 *
 * Loop1Fast e separado de Loop1 porque o executor do micro-ROS bloqueia por milissegundos
 * (rede) e nao pode atrasar a leitura do MPU a 1 kHz.
 */
class SelfBalanceMotoManager {
 public:
  static SelfBalanceMotoManager& instance() { static SelfBalanceMotoManager m; return m; }

  void Setup() {
    TERMINAL_PORT.begin(TERMINAL_BAUD);

    // I2C compartilhado (MPU6050 + display)
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(I2C_FREQ_HZ);
    Wire.setTimeOut(20);

    // atuadores e sensores
    Servo::instance().begin();
    MoveMotor::instance().begin();
    InertialMotor::instance().begin();
    Display::instance().begin();
    AngleSensor::instance().begin();
    ControlPID::instance().begin();
    ControllerTerminal::instance().begin(TERMINAL_PORT);

    // nos micro-ROS: os callbacks sao tratados aqui no Manager
    balance_.setGainsCallback(&SelfBalanceMotoManager::onPidGainsStatic, this);
    control_.setCommandCallback(&SelfBalanceMotoManager::onControlCmdStatic, this);
    balance_.setupTopics();
    control_.setupTopics();

    // threads
    xTaskCreatePinnedToCore(&SelfBalanceMotoManager::pidTask,      "pid",      6144, nullptr, configMAX_PRIORITIES - 1, nullptr, 0);
    xTaskCreatePinnedToCore(&SelfBalanceMotoManager::terminalTask, "terminal", 6144, nullptr, 2,                        nullptr, 0);
    xTaskCreatePinnedToCore(&SelfBalanceMotoManager::fastTask,     "fast1k",   6144, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);

    AngleSensor::instance().requestCalibration();       // bias do giro no boot (moto parada por 1 s)

    // Wi-Fi sem bloquear: o micro-ROS so e configurado quando conectar (ver Loop1)
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    tWifi_ = millis();
  }

  void Loop0() { ControllerTerminal::instance().run(); }

  void Loop1() {
    const uint32_t now = millis();
    updateDisplay();
    microRosStep(now);
    deadman(now);
    vTaskDelay(1);
  }

  void Loop1Fast() {
    AngleSensor::instance().serviceOnce(pdMS_TO_TICKS(2));   // atende o ControlPID; no maximo 2 ms parado
    Display::instance().service();                           // 1 pedaco do frame por ciclo
  }

  // ---- callbacks dos nos (rodam no executor do micro-ROS, core 1) ----
  void onPidGains(const float *v, size_t n) {
    if (n < 3) return;
    ControlPID::instance().updatePID(clean(v[0]), clean(v[1]), clean(v[2]));
  }

  void onControlCmd(const float *v, size_t n) {
    if (n < 2) return;
    float steer = clampUnit(clean(v[0]));
    float trac  = clampUnit(clean(v[1]));
#if STEER_INVERT
    steer = -steer;
#endif
    Servo::instance().setPosition((uint8_t)((steer + 1.0f) * 127.5f + 0.5f));
    const int16_t pwm = (int16_t)lroundf(trac * (float)MOTOR_PWM_MAX);
    MoveMotor::instance().setPWMValue(pwm);
    lastCmdMs_ = millis();
    rosTractionActive_ = (pwm != 0);
    cmdSeen_ = true;
  }

  SelfBalanceMotoManager(const SelfBalanceMotoManager&) = delete;
  SelfBalanceMotoManager& operator=(const SelfBalanceMotoManager&) = delete;

 private:
  SelfBalanceMotoManager() {}

  enum RosState : uint8_t { WIFI_WAIT, WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };

  // ---------- entradas das tasks ----------
  static void pidTask(void *)      { ControlPID::instance().run(); }
  static void terminalTask(void *) { for (;;) { SelfBalanceMotoManager::instance().Loop0(); vTaskDelay(1); } }
  static void fastTask(void *)     { for (;;) { SelfBalanceMotoManager::instance().Loop1Fast(); } }

  static void onPidGainsStatic(const float *v, size_t n, void *ctx) { ((SelfBalanceMotoManager *)ctx)->onPidGains(v, n); }
  static void onControlCmdStatic(const float *v, size_t n, void *ctx) { ((SelfBalanceMotoManager *)ctx)->onControlCmd(v, n); }

  static float clean(float x) { return isnan(x) ? 0.0f : x; }
  static float clampUnit(float x) { return x < -1.0f ? -1.0f : (x > 1.0f ? 1.0f : x); }

  // ---------- seguranca ----------
  void stopRosTraction() {
    if (rosTractionActive_) { MoveMotor::instance().setPWMValue(0); rosTractionActive_ = false; }
  }
  void deadman(uint32_t /*now*/) {
    // So atua sobre tracao comandada por ROS (a do terminal "trac" nao e afetada).
    if (!rosTractionActive_) return;
    const int32_t age = (int32_t)(millis() - lastCmdMs_);   // millis() novo + comparacao com sinal
    if (age > (int32_t)CMD_TIMEOUT_MS) stopRosTraction();
  }

  // ---------- display 24 Hz ----------
  void updateDisplay() {
    const uint32_t nowUs = micros();
    if ((int32_t)(nowUs - nextDispUs_) < 0) return;
    if (Display::instance().update(buildScreenTexts())) {
      nextDispUs_ += 1000000UL / DISPLAY_HZ;
      if ((int32_t)(nowUs - nextDispUs_) > 0) nextDispUs_ = nowUs + 1000000UL / DISPLAY_HZ;
    }
  }

  const char *rosText() const {
    switch (state_) {
      case WIFI_WAIT:        return "WIFI";
      case WAITING_AGENT:    return "AGENT?";
      case AGENT_AVAILABLE:  return "CONECTA";
      case AGENT_CONNECTED:  return "OK";
      default:               return "PERDIDO";
    }
  }

  std::vector<std::string> buildScreenTexts() {
    const ControlPID::Snapshot s = ControlPID::instance().getSnapshot();
    const ControlPID::Params p = ControlPID::instance().getParams();
    char b[32];
    std::vector<std::string> t;
    t.reserve(4);

    switch (Display::instance().getScreen()) {
      case CONTROL_SCREEN: {
        const uint8_t pos = Servo::instance().getPosition();
        float steer = ((float)pos / 127.5f) - 1.0f;
#if STEER_INVERT
        steer = -steer;
#endif
        const int16_t pwm = MoveMotor::instance().getPWMValue();
        snprintf(b, sizeof(b), "CONTROL  ROS:%s", rosText());                            t.push_back(b);
        snprintf(b, sizeof(b), "Guidao:%+5.2f (%3u)", (double)steer, (unsigned)pos);     t.push_back(b);
        snprintf(b, sizeof(b), "Trac:%+5d (%+4.2f)", (int)pwm, (double)pwm / MOTOR_PWM_MAX); t.push_back(b);
        if (cmdSeen_) snprintf(b, sizeof(b), "Cmd ha %lums", (unsigned long)(millis() - lastCmdMs_));
        else          snprintf(b, sizeof(b), "Cmd: nenhum");
        t.push_back(b);
        break;
      }
      case DEBUG_SCREEN: {
        snprintf(b, sizeof(b), "mpu:%d cal:%d", (int)s.mpuOk, (int)s.calibrating);       t.push_back(b);
        snprintf(b, sizeof(b), "ovr:%lu max:%luus", (unsigned long)s.overruns, (unsigned long)s.maxDtUs); t.push_back(b);
        snprintf(b, sizeof(b), "drop:%lu heap:%uk", (unsigned long)s.drops, (unsigned)(ESP.getFreeHeap() / 1024)); t.push_back(b);
        if (WiFi.status() == WL_CONNECTED) snprintf(b, sizeof(b), "%s", WiFi.localIP().toString().c_str());
        else                               snprintf(b, sizeof(b), "sem WiFi");
        t.push_back(b);
        break;
      }
      default: {   // BALANCE_SCREEN
        snprintf(b, sizeof(b), "V:%+5.0frpm U:%+5d", (double)s.speed, (int)s.pwm);       t.push_back(b);
        snprintf(b, sizeof(b), "P%.1f I%.2f D%.3f", (double)p.kp, (double)p.ki, (double)p.kd); t.push_back(b);
        snprintf(b, sizeof(b), "Ang:%+6.2f Sp:%+5.1f", (double)s.angle, (double)p.setpoint);   t.push_back(b);
        snprintf(b, sizeof(b), "Err:%+6.2f CTRL:%s", (double)s.err, s.ctrlOn ? "ON" : "OFF");  t.push_back(b);
        break;
      }
    }
    return t;
  }

  // ---------- micro-ROS (maquina de estados com reconexao ao agent) ----------
  bool createEntities() {
    allocator_ = rcl_get_default_allocator();
    if (rclc_support_init(&support_, 0, NULL, &allocator_) != RCL_RET_OK) return false;
    supportReady_ = true;

    if (!balance_.create(&support_)) return false;
    // Se a biblioteca micro-ROS foi compilada com RMW_UXRCE_MAX_NODES=1, o segundo no reutiliza o primeiro.
    if (!control_.create(&support_, balance_.rclNode())) return false;

    if (rclc_executor_init(&executor_, &support_.context, MICROROS_EXECUTOR_HANDLES, &allocator_) != RCL_RET_OK) return false;
    executorReady_ = true;
    if (!balance_.addToExecutor(&executor_)) return false;
    if (!control_.addToExecutor(&executor_)) return false;
    return true;
  }

  void destroyEntities() {
    if (supportReady_) {
      rmw_context_t *ctx = rcl_context_get_rmw_context(&support_.context);
      (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
    }
    control_.destroy();      // antes do balance_: pode estar usando o no dele
    balance_.destroy();
    if (executorReady_) { rclc_executor_fini(&executor_); executorReady_ = false; }
    if (supportReady_)  { rclc_support_fini(&support_);   supportReady_ = false; }
  }

  void publishTelemetry() {
    const ControlPID::Snapshot s = ControlPID::instance().getSnapshot();
    balance_.publishTelemetry(s.angle, s.rate, s.speed, (float)s.pwm);

    const uint8_t pos = Servo::instance().getPosition();
    float steer = ((float)pos / 127.5f) - 1.0f;
#if STEER_INVERT
    steer = -steer;
#endif
    const int16_t pwm = MoveMotor::instance().getPWMValue();
    control_.publishTelemetry(steer, (float)pwm / (float)MOTOR_PWM_MAX, (float)pwm);
  }

  void microRosStep(uint32_t now) {
    switch (state_) {
      case WIFI_WAIT:
        if (WiFi.status() == WL_CONNECTED) {
          set_microros_wifi_transports(WIFI_SSID, WIFI_PASS, AGENT_IP, AGENT_PORT);   // ja conectado: retorna logo
          state_ = WAITING_AGENT;
          tPing_ = now;
        } else if (now - tWifi_ > 15000) {
          tWifi_ = now;
          WiFi.disconnect();
          WiFi.begin(WIFI_SSID, WIFI_PASS);
        }
        break;

      case WAITING_AGENT:
        if (now - tPing_ >= 500) {
          tPing_ = now;
          if (rmw_uros_ping_agent(50, 1) == RMW_RET_OK) state_ = AGENT_AVAILABLE;
        }
        break;

      case AGENT_AVAILABLE:
        if (createEntities()) {
          state_ = AGENT_CONNECTED;
          tPing_ = now;
          tPub_ = now;
        } else {
          destroyEntities();
          state_ = WAITING_AGENT;
        }
        break;

      case AGENT_CONNECTED:
        if (now - tPing_ >= 200) {
          tPing_ = now;
          if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) { state_ = AGENT_DISCONNECTED; break; }
        }
        rclc_executor_spin_some(&executor_, RCL_MS_TO_NS(5));
        if (now - tPub_ >= ROS_PUBLISH_PERIOD_MS) {
          tPub_ = now;
          publishTelemetry();
        }
        break;

      case AGENT_DISCONNECTED:
        stopRosTraction();                    // perdeu o agent: nao deixa a moto andando
        destroyEntities();
        state_ = WAITING_AGENT;
        break;
    }
  }

  // ---------- membros ----------
  BalanceNode balance_;
  ControlNode control_;

  rclc_support_t support_;
  rcl_allocator_t allocator_;
  rclc_executor_t executor_;
  bool supportReady_ = false, executorReady_ = false;

  RosState state_ = WIFI_WAIT;
  uint32_t tWifi_ = 0, tPing_ = 0, tPub_ = 0, nextDispUs_ = 0;

  volatile uint32_t lastCmdMs_ = 0;
  volatile bool rosTractionActive_ = false, cmdSeen_ = false;
};
