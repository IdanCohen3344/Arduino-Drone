#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>
#include <Servo.h>

class Motors {
public:
  void begin();

  void stop();

  void run(float throttle, float roll, float pitch, float yaw);

private:
  void writeMotor(int index, int us);

  Servo _esc[4];
};

#endif