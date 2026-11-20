#ifndef ATTITUDE_ESTIMATOR_H
#define ATTITUDE_ESTIMATOR_H

#include <Arduino.h>
#include "Imu.h"
#include "KalmanFilter.h"

// Absolute roll / pitch angle of the drone (degrees, 0 = level).
// Fuses gyro rates + accelerometer angles with one Kalman filter per axis.
//
// Yaw is NOT estimated here: with only an MPU6050 (no magnetometer) there is no
// absolute heading reference, so yaw stays a pure rate controller.
class AttitudeEstimator {
public:
  AttitudeEstimator();

  // Call once after imu.begin(): starts the filters from the accel angle measured
  // while the drone was standing still, so there is no convergence wait.
  void begin(const Imu& imu);

  // Call every loop right after a successful imu.update().
  void update(const Imu& imu, float dt);

  float roll()  const { return _roll.angle(); }    // deg, + = same direction as positive gyro-X rate
  float pitch() const { return _pitch.angle(); }   // deg, + = same direction as positive gyro-Y rate
  float rollUncertainty()  const { return _roll.uncertainty(); }
  float pitchUncertainty() const { return _pitch.uncertainty(); }
  bool  valid() const { return _valid; }

  void printAngles(const Imu& imu, unsigned long periodMs);

private:
  KalmanFilter1D _roll;
  KalmanFilter1D _pitch;
  bool _valid = false;
};

#endif
