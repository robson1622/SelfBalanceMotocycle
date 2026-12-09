#pragma once
#include "Motor.h"

// Motor de tracao (roda traseira): grau de liberdade de mover para frente e para tras.
class MoveMotor : public Motor {
 public:
  static MoveMotor& instance() { static MoveMotor inst; return inst; }
  const char* name() const override { return "MoveMotor"; }

  MoveMotor(const MoveMotor&) = delete;
  MoveMotor& operator=(const MoveMotor&) = delete;

 private:
  MoveMotor() : Motor(PIN_MOVE_IN1, PIN_MOVE_IN2) {}
};
