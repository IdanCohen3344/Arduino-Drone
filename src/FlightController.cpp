#include "FlightController.h"
#include "FailSafe.h"

void FlightController::reset() {
  _pidRoll.reset();
  _pidPitch.reset();
  _pidYaw.reset();
}

void FlightController::update(const ControlState& state, const Imu& imu,
                              const AttitudeEstimator& attitude, float dt) {
  dt = constrain(dt, 0.001f, 0.02f);

  // ---- in-flight protections (latched through disarmSystem) ----
  if (systemArmed) {
    if (!imu.ok() || !attitude.valid()) {
      disarmSystem("IMU failure");
    } else if (USE_ANGLE_MODE &&
               (fabsf(attitude.roll())  > TILT_CUTOFF_DEG ||
                fabsf(attitude.pitch()) > TILT_CUTOFF_DEG)) {
      disarmSystem("tilt limit exceeded");
    }
  }

  bool shouldRun = systemArmed && !state.emergencyStop&& imu.ok() && state.throttle > THROTTLE_CUTOFF;

  if (!shouldRun) {
    _motors.stop();
    reset();
    return;
  }

  // ---- desired rotation rates (deg/s) ----
  float desiredRateRoll, desiredRatePitch;

  if (USE_ANGLE_MODE) {
    // Outer loop: stick -> target angle, angle error -> desired rate
    float targetRoll  = ANGLE_SCALE * (state.roll  - APP_CENTER);
    float targetPitch = ANGLE_SCALE * (state.pitch - APP_CENTER);

    desiredRateRoll  = constrain(P_ANGLE_ROLL  * (targetRoll  - attitude.roll()),
                                 -ANGLE_RATE_LIMIT, ANGLE_RATE_LIMIT);
    desiredRatePitch = constrain(P_ANGLE_PITCH * (targetPitch - attitude.pitch()),
                                 -ANGLE_RATE_LIMIT, ANGLE_RATE_LIMIT);
  } else {
    desiredRateRoll  = RATE_SCALE * (state.roll  - APP_CENTER);
    desiredRatePitch = RATE_SCALE * (state.pitch - APP_CENTER);
  }
  float desiredRateYaw = RATE_SCALE * (state.yaw - APP_CENTER);
 if (state.throttle < I_ACTIVE_THROTTLE) {
    _pidRoll.resetIntegral();
    _pidPitch.resetIntegral();
    _pidYaw.resetIntegral();
  }
  // ---- inner loop: rate PID ----
  float inputRoll  = _pidRoll.update(desiredRateRoll   - imu.roll(),  dt);
  float inputPitch = _pidPitch.update(desiredRatePitch - imu.pitch(), dt);
  float inputYaw   = _pidYaw.update(desiredRateYaw     - imu.yaw(),   dt);

  float throttle = (float)(PULSE_STOP + state.throttle);
  if (throttle > THROTTLE_INPUT_LIMIT) throttle = THROTTLE_INPUT_LIMIT;

  _motors.run(throttle, inputRoll, inputPitch, inputYaw);
}
