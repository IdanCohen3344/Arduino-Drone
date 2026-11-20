#ifndef IMU_H
#define IMU_H
 
#include <Arduino.h>
 
// MPU6050 driver: gyro rates (bias-corrected) + accelerometer + accel-only tilt angles.
// The sensor must be mounted flat (Z axis up).
class Imu {
public:
  // Wakes the sensor and calibrates the gyro bias. Keep the drone STILL and LEVEL.
  bool begin();
 
  // Reads accel + gyro in one I2C burst. Returns false if the read failed.
  bool update();
 
  // Gyro rates, bias corrected
  float roll()  const { return _roll; }   // deg/s (about X)
  float pitch() const { return _pitch; }  // deg/s (about Y)
  float yaw()   const { return _yaw; }    // deg/s (about Z)

  // Accelerometer
  float accX() const { return _ax; }      // g
  float accY() const { return _ay; }      // g
  float accZ() const { return _az; }      // g
  float accNorm() const { return _accNorm; }
  bool  accValid() const;                 // |a| close to 1g -> accel angle can be trusted

  // Absolute tilt from gravity only (noisy, no drift) - input of the Kalman filter
  float accAngleRoll()  const { return _accAngleRoll; }   // deg
  float accAnglePitch() const { return _accAnglePitch; }  // deg
 
  bool ok() const;
 
  void printRates(unsigned long periodMs);
 
private:
  struct Sample { float gx, gy, gz, ax, ay, az; };
  enum CalResult { CAL_OK, CAL_NO_DATA, CAL_MOTION };

  bool writeReg(uint8_t reg, uint8_t value);
  bool readSample(Sample& s);
  CalResult calibrate();
  void computeAccAngles();
 
  float _roll = 0, _pitch = 0, _yaw = 0;
  float _biasRoll = 0, _biasPitch = 0, _biasYaw = 0;
  float _ax = 0, _ay = 0, _az = 1.0f, _accNorm = 1.0f;
  float _accAngleRoll = 0, _accAnglePitch = 0;
  int _failCount = 0;
  bool _calibrated = false;
};
 
#endif
