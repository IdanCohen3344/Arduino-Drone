#include "PidController.h"
#include <Arduino.h>
#include "Config.h"

float PidController::update(float error, float dt) {
  // First sample after a reset: pretend the error did not change, otherwise
  // (error - 0)/dt gives a huge D-term spike the moment the motors start.
  float prev = _hasPrev ? _prevError : error;

  float pTerm = _kp * error;

  _iTerm += _ki * (error + prev) * dt / 2.0f;
  _iTerm = constrain(_iTerm, -PID_LIMIT, PID_LIMIT);

  float dTerm = _kd * (error - prev) / dt;

  float output = pTerm + _iTerm + dTerm;
  output = constrain(output, -PID_LIMIT, PID_LIMIT);

  _prevError = error;
  _hasPrev = true;
  return output;
}

void PidController::reset() {
  _prevError = 0;
  _iTerm = 0;
  _hasPrev = false;
}
