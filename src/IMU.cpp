#include "Imu.h"
#include <Wire.h>
#include "Config.h"

static const uint8_t REG_PWR_MGMT_1  = 0x6B;
static const uint8_t REG_CONFIG      = 0x1A;  // DLPF
static const uint8_t REG_GYRO_CONFIG = 0x1B;  
static const uint8_t REG_GYRO_XOUT_H = 0x43;

static const float GYRO_LSB_PER_DPS = 65.5f;  // ±500 deg/s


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

bool Imu::readRaw(float& roll, float& pitch, float& yaw) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_GYRO_XOUT_H);
  if (Wire.endTransmission() != 0) return false;

  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;

  int16_t gx = readInt16();
  int16_t gy = readInt16();
  int16_t gz = readInt16();

  roll  = (float)gx / GYRO_LSB_PER_DPS;
  pitch = (float)gy / GYRO_LSB_PER_DPS;
  yaw   = (float)gz / GYRO_LSB_PER_DPS;
  return true;
}

bool Imu::begin() {
  Wire.begin();
  Wire.setClock(400000);
  delay(250);

  if (!writeReg(REG_PWR_MGMT_1, 0x00)) return false;   
  delay(100);
  if (!writeReg(REG_CONFIG, 0x05)) return false;       // low-pass ~10Hz
  if (!writeReg(REG_GYRO_CONFIG, 0x08)) return false;  // ±500 deg/s
  delay(50);

  return calibrate();
}

bool Imu::calibrate() {
  float sumR = 0, sumP = 0, sumY = 0;
  int good = 0;

  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
    float r, p, y;
    if (readRaw(r, p, y)) {
      sumR += r;
      sumP += p;
      sumY += y;
      good++;
    }
    delay(1);
  }

  if (good < CALIBRATION_SAMPLES / 2) return false;

  _biasRoll  = sumR / good;
  _biasPitch = sumP / good;
  _biasYaw   = sumY / good;
  _calibrated = true;
  _failCount = 0;
  return true;
}

bool Imu::update() {
  float r, p, y;
  if (!readRaw(r, p, y)) {
    _failCount++;
    return false; 
  }
  _failCount = 0;
  _roll  = r - _biasRoll;
  _pitch = p - _biasPitch;
  _yaw   = y - _biasYaw;
  return true;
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