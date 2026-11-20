#include "KalmanFilter.h"

void KalmanFilter1D::reset(float angleDeg, float uncertainty) {
  _angle = angleDeg;
  _uncertainty = uncertainty;
}

void KalmanFilter1D::predict(float rateDps, float dt) {
  _angle += dt * rateDps;
  _uncertainty += dt * dt * _gyroVar;
}

void KalmanFilter1D::correct(float measuredAngleDeg) {
  float gain = _uncertainty / (_uncertainty + _measVar);
  _angle += gain * (measuredAngleDeg - _angle);
  _uncertainty = (1.0f - gain) * _uncertainty;
}
