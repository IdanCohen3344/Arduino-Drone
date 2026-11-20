#include "AttitudeEstimator.h"
#include "Config.h"

AttitudeEstimator::AttitudeEstimator()
  : _roll(KALMAN_GYRO_STD_DPS, KALMAN_ACC_STD_DEG),
    _pitch(KALMAN_GYRO_STD_DPS, KALMAN_ACC_STD_DEG) {}

void AttitudeEstimator::begin(const Imu& imu) {
  _roll.reset(imu.accAngleRoll(),   KALMAN_INIT_UNCERTAINTY);
  _pitch.reset(imu.accAnglePitch(), KALMAN_INIT_UNCERTAINTY);
  _valid = true;
}

void AttitudeEstimator::update(const Imu& imu, float dt) {
  if (!_valid) return;

  // A long stall (e.g. a slow WiFi call) must not make the integration explode.
  dt = constrain(dt, 0.0005f, 0.05f);

  // 1) predict with the gyro (roll = rotation about X, pitch = about Y)
  _roll.predict(imu.roll(), dt);
  _pitch.predict(imu.pitch(), dt);

  // 2) correct with the accelerometer, but only when it is measuring gravity
  //    (not hard acceleration or heavy vibration).
  if (imu.accValid()) {
    _roll.correct(imu.accAngleRoll());
    _pitch.correct(imu.accAnglePitch());
  }
}

void AttitudeEstimator::printAngles(const Imu& imu, unsigned long periodMs) {
  static unsigned long last = 0;
  unsigned long now = millis();
  if (now - last < periodMs) return;
  last = now;

  // "name:value" pairs -> readable in the Serial Monitor and plottable in the Serial Plotter
  Serial.print("Roll:");      Serial.print(roll(), 1);
  Serial.print(" Pitch:");    Serial.print(pitch(), 1);
  Serial.print(" AccRoll:");  Serial.print(imu.accAngleRoll(), 1);
  Serial.print(" AccPitch:"); Serial.println(imu.accAnglePitch(), 1);
}
