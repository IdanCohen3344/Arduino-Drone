#ifndef IMU_H
#define IMU_H
 
#include <Arduino.h>
 
class Imu {
public:
  bool begin();
 
  bool update();
 
  float roll()  const { return _roll; }   // deg/s
  float pitch() const { return _pitch; }  // deg/s
  float yaw()   const { return _yaw; }    // deg/s
 
  bool ok() const;
 
  void printRates(unsigned long periodMs);
 
private:
  bool writeReg(uint8_t reg, uint8_t value);
  bool readRaw(float& roll, float& pitch, float& yaw);
  bool calibrate();
 
  float _roll = 0, _pitch = 0, _yaw = 0;
  float _biasRoll = 0, _biasPitch = 0, _biasYaw = 0;
  int _failCount = 0;
  bool _calibrated = false;
};
 
#endif