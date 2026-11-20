#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>
#include <Servo.h>

class Motors {
public:
  void begin();

  void attach();

  void writeAllRaw(int us);

  void stop();

  void run(float throttle, float roll, float pitch, float yaw);

  // Last pulse (us) written to motor i - for debugging
  int output(int index) const { return _out[index]; }

private:
  void writeMotor(int index, int us);

  Servo _esc[4];
  int   _out[4] = {1000, 1000, 1000, 1000};
};

#endif
