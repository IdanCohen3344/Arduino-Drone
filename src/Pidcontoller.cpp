#include "PidController.h"
#include <Arduino.h>
#include "Config.h"

float PidController::update(float error, float dt) {
  float pTerm = _kp * error;

  _iTerm += _ki * (error + _prevError) * dt / 2.0f;
  _iTerm = constrain(_iTerm, -PID_LIMIT, PID_LIMIT);

  float dTerm = _kd * (error - _prevError) / dt;

  float output = pTerm + _iTerm + dTerm;
  output = constrain(output, -PID_LIMIT, PID_LIMIT);

  _prevError = error;
  return output;
}

void PidController::reset() {
  _prevError = 0;
  _iTerm = 0;
}