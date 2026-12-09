#pragma once
#include "Node.h"

/*
 * ControlNode (movimento)
 *   Assina: TOPIC_CONTROL_CMD = [guidao, tracao]  (ambos em [-1, 1]; guidao negativo = esquerda,
 *           tracao positiva = frente, negativa = re; valores fora da faixa sao saturados)
 *   Publica: TOPIC_CONTROL_TELEMETRY = [guidao, tracao, pwm_tracao]
 *           (nao ha encoder na tracao: "tracao" e o comando normalizado aplicado)
 * O callback de comandos e fornecido pelo Manager.
 */
class ControlNode : public Node {
 public:
  ControlNode() : Node(NODE_CONTROL_NAME) {}

  void setCommandCallback(FloatsCallback cb, void *ctx) { cb_ = cb; ctx_ = ctx; }

  void setupTopics() override {
    addPublisher(TOPIC_CONTROL_TELEMETRY);
    if (cb_) subscribe(TOPIC_CONTROL_CMD, cb_, ctx_);
  }

  bool publishTelemetry(float steer, float tractionSpeed, float tractionPwm) {
    const float v[3] = { steer, tractionSpeed, tractionPwm };
    return publish(TOPIC_CONTROL_TELEMETRY, v, 3);
  }

 private:
  FloatsCallback cb_ = nullptr;
  void *ctx_ = nullptr;
};
