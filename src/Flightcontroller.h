#ifndef FLIGHT_CONTROLLER_H
#define FLIGHT_CONTROLLER_H

#include "ControlState.h"
#include "Imu.h"
#include "AttitudeEstimator.h"
#include "Motors.h"
#include "PidController.h"
#include "Config.h"

// Cascaded controller:
//   ANGLE mode: stick -> desired angle -> (P) -> desired rate -> rate PID -> motors
//   RATE  mode: stick -> desired rate -> rate PID -> motors
// Yaw is always a rate controller.
class FlightController {
public:
  explicit FlightController(Motors& motors)
    : _motors(motors),
      _pidRoll(P_RATE_ROLL, I_RATE_ROLL, D_RATE_ROLL),
      _pidPitch(P_RATE_PITCH, I_RATE_PITCH, D_RATE_PITCH),
      _pidYaw(P_RATE_YAW, I_RATE_YAW, D_RATE_YAW) {}

  void update(const ControlState& state, const Imu& imu, const AttitudeEstimator& attitude, float dt);

  void reset();

private:
  Motors& _motors;
  PidController _pidRoll;
  PidController _pidPitch;
  PidController _pidYaw;
};

#endif
