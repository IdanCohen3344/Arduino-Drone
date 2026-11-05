#include "FlightController.h"
#include "FailSafe.h"

void FlightController::reset() {
  _pidRoll.reset();
  _pidPitch.reset();
  _pidYaw.reset();
}

void FlightController::update(const ControlState& state, const Imu& imu, float dt) {
  dt = constrain(dt, 0.001f, 0.02f);

  bool shouldRun = systemArmed
                   && !state.emergencyStop
                   && imu.ok()
                   && state.throttle > THROTTLE_CUTOFF;

  if (!shouldRun) {
    _motors.stop();
    reset();
    return;
  }

  float desiredRoll  = RATE_SCALE * (state.roll  - APP_CENTER);
  float desiredPitch = RATE_SCALE * (state.pitch - APP_CENTER);
  float desiredYaw   = RATE_SCALE * (state.yaw   - APP_CENTER);

  float inputRoll  = _pidRoll.update(desiredRoll   - imu.roll(),  dt);
  float inputPitch = _pidPitch.update(desiredPitch - imu.pitch(), dt);
  float inputYaw   = _pidYaw.update(desiredYaw     - imu.yaw(),   dt);

  float throttle = (float)(PULSE_STOP + state.throttle);
  if (throttle > THROTTLE_INPUT_LIMIT) throttle = THROTTLE_INPUT_LIMIT;

  _motors.run(throttle, inputRoll, inputPitch, inputYaw);
}