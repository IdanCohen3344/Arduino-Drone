#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

class PidController {
public:
  PidController(float kp, float ki, float kd)
    : _kp(kp), _ki(ki), _kd(kd) {}

  float update(float error, float dt);

void reset();
void resetIntegral() { _iTerm = 0; }
private:
  float _kp, _ki, _kd;
  float _prevError = 0;
  float _iTerm = 0;
  bool  _hasPrev = false;   // false right after reset(): no valid previous error yet
};

#endif
