#pragma once
#include "Node.h"

/*
 * BalanceNode (estabilidade)
 *   Publica periodicamente: leituras do MPU6050, do encoder (photoswitch) do volante e PWM do volante
 *     TOPIC_BALANCE_TELEMETRY = [angulo_deg, taxa_dps, velocidade_rpm, pwm]
 *   Assina: constantes de controle   TOPIC_PID_GAINS = [kp, ki, kd]
 *     (sobrescrevem os valores iniciais definidos em config.h)
 * O callback de ganhos e fornecido pelo Manager.
 */
class BalanceNode : public Node {
 public:
  BalanceNode() : Node(NODE_BALANCE_NAME) {}

  void setGainsCallback(FloatsCallback cb, void *ctx) { cb_ = cb; ctx_ = ctx; }

  void setupTopics() override {
    addPublisher(TOPIC_BALANCE_TELEMETRY);
    if (cb_) subscribe(TOPIC_PID_GAINS, cb_, ctx_);
  }

  bool publishTelemetry(float angleDeg, float rateDps, float speedRpm, float pwm) {
    const float v[4] = { angleDeg, rateDps, speedRpm, pwm };
    return publish(TOPIC_BALANCE_TELEMETRY, v, 4);
  }

 private:
  FloatsCallback cb_ = nullptr;
  void *ctx_ = nullptr;
};
