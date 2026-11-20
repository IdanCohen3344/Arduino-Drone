#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

// 1-D Kalman filter for a single tilt angle (roll OR pitch).
//
//   state        : angle in degrees
//   input        : gyro rate in deg/s  (prediction step, integrates the gyro)
//   measurement  : accelerometer angle in degrees (correction step, removes the gyro drift)
//

class KalmanFilter1D {
public:
  KalmanFilter1D(float gyroStdDps, float measStdDeg)
    : _gyroVar(gyroStdDps * gyroStdDps),
      _measVar(measStdDeg * measStdDeg) {}

  void reset(float angleDeg, float uncertainty);

  // Prediction: angle += rate * dt, uncertainty grows by the gyro noise.
  void predict(float rateDps, float dt);

  // Correction: blend in the accelerometer angle using the Kalman gain.
  void correct(float measuredAngleDeg);

  float angle() const       { return _angle; }
  float uncertainty() const { return _uncertainty; }

private:
  float _gyroVar;
  float _measVar;
  float _angle = 0.0f;
  float _uncertainty = 4.0f;
};

#endif
