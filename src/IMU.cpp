#include "Imu.h"
#include <Wire.h>
#include "Config.h"

static const uint8_t REG_PWR_MGMT_1    = 0x6B;
static const uint8_t REG_CONFIG        = 0x1A;  // DLPF
static const uint8_t REG_GYRO_CONFIG   = 0x1B;  
static const uint8_t REG_ACCEL_CONFIG  = 0x1C;
static const uint8_t REG_ACCEL_XOUT_H  = 0x3B;  // burst: accel XYZ, temp, gyro XYZ (14 bytes)

static const float GYRO_LSB_PER_DPS = 65.5f;    // ±500 deg/s
static const float ACCEL_LSB_PER_G  = 4096.0f;  // ±8 g


static int16_t readInt16() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

bool Imu::writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool Imu::readSample(Sample& s) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission() != 0) return false;

  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;

  int16_t ax = readInt16();
  int16_t ay = readInt16();
  int16_t az = readInt16();
  readInt16();                 // temperature - not used
  int16_t gx = readInt16();
  int16_t gy = readInt16();
  int16_t gz = readInt16();

  s.ax = (float)ax / ACCEL_LSB_PER_G;
  s.ay = (float)ay / ACCEL_LSB_PER_G;
  s.az = (float)az / ACCEL_LSB_PER_G;
  s.gx = (float)gx / GYRO_LSB_PER_DPS;
  s.gy = (float)gy / GYRO_LSB_PER_DPS;
  s.gz = (float)gz / GYRO_LSB_PER_DPS;
  return true;
}

// Tilt angles from the gravity vector. Sign convention matches the gyro axes:
// positive roll angle <-> positive gyro-X rate, positive pitch angle <-> positive gyro-Y rate.
void Imu::computeAccAngles() {
  _accNorm = sqrtf(_ax * _ax + _ay * _ay + _az * _az);
  _accAngleRoll  =  atan2f(_ay, sqrtf(_ax * _ax + _az * _az)) * RAD_TO_DEG - ANGLE_TRIM_ROLL_DEG;
  _accAnglePitch = -atan2f(_ax, sqrtf(_ay * _ay + _az * _az)) * RAD_TO_DEG - ANGLE_TRIM_PITCH_DEG;
}

bool Imu::begin() {
  Wire.begin();
  Wire.setClock(400000);
  delay(250);

  if (!writeReg(REG_PWR_MGMT_1, 0x00)) return false;   
  delay(100);
  if (!writeReg(REG_CONFIG, IMU_DLPF_CFG)) return false;
  if (!writeReg(REG_GYRO_CONFIG, 0x08)) return false;   // ±500 deg/s
  if (!writeReg(REG_ACCEL_CONFIG, 0x10)) return false;  // ±8 g
  delay(50);

  for (int attempt = 1; attempt <= IMU_CAL_ATTEMPTS; attempt++) {
    CalResult r = calibrate();
    if (r == CAL_OK) return true;
    if (r == CAL_NO_DATA) return false;

    Serial.print("Drone moved during calibration - keep it STILL. Retry ");
    Serial.print(attempt);
    Serial.print("/");
    Serial.println(IMU_CAL_ATTEMPTS);
    delay(500);
  }
  return false;
}

Imu::CalResult Imu::calibrate() {
  float sumG[3] = {0, 0, 0};
  float sumA[3] = {0, 0, 0};
  float minG[3] = {0, 0, 0};
  float maxG[3] = {0, 0, 0};
  int good = 0;

  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
    Sample s;
    if (readSample(s)) {
      float g[3] = {s.gx, s.gy, s.gz};
      float a[3] = {s.ax, s.ay, s.az};
      for (int k = 0; k < 3; k++) {
        sumG[k] += g[k];
        sumA[k] += a[k];
        if (good == 0 || g[k] < minG[k]) minG[k] = g[k];
        if (good == 0 || g[k] > maxG[k]) maxG[k] = g[k];
      }
      good++;
    }
    delay(1);
  }

  if (good < CALIBRATION_SAMPLES / 2) return CAL_NO_DATA;

  // A gyro that moved during calibration would give a wrong bias -> reject.
  for (int k = 0; k < 3; k++) {
    if (maxG[k] - minG[k] > IMU_CAL_MAX_RANGE_DPS) return CAL_MOTION;
  }

  _biasRoll  = sumG[0] / good;
  _biasPitch = sumG[1] / good;
  _biasYaw   = sumG[2] / good;

  // Average gravity vector while standing still -> starting angle for the Kalman filter
  _ax = sumA[0] / good;
  _ay = sumA[1] / good;
  _az = sumA[2] / good;
  computeAccAngles();

  _calibrated = true;
  _failCount = 0;
  return CAL_OK;
}

bool Imu::update() {
  Sample s;
  if (!readSample(s)) {
    _failCount++;
    return false; 
  }
  _failCount = 0;

  _roll  = s.gx - _biasRoll;
  _pitch = s.gy - _biasPitch;
  _yaw   = s.gz - _biasYaw;

  _ax = s.ax;
  _ay = s.ay;
  _az = s.az;
  computeAccAngles();
  return true;
}

bool Imu::accValid() const {
  return _accNorm >= ACC_VALID_MIN_G && _accNorm <= ACC_VALID_MAX_G;
}

bool Imu::ok() const {
  return _calibrated && _failCount < IMU_MAX_FAILS;
}

void Imu::printRates(unsigned long periodMs) {
  static unsigned long last = 0;
  unsigned long now = millis();
  if (now - last < periodMs) return;
  last = now;

  Serial.print("RateRoll: ");
  Serial.print(_roll);
  Serial.print(" RatePitch: ");
  Serial.print(_pitch);
  Serial.print(" RateYaw: ");
  Serial.println(_yaw);
}
