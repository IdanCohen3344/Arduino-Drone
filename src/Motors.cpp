#include "Motors.h"
#include "Config.h"

void Motors::begin() {
  for (int i = 0; i < 4; i++) {
    _esc[i].attach(ESC_PINS[i], 1000, 2000);
  }
  stop();  
  delay(ESC_ARM_TIME_MS);
}

void Motors::writeMotor(int index, int us) {
  _esc[index].writeMicroseconds(MOTOR_ENABLED[index] ? us : PULSE_STOP);
}

void Motors::stop() {
  for (int i = 0; i < 4; i++) {
    writeMotor(i, PULSE_STOP);
  }
}

void Motors::run(float throttle, float roll, float pitch, float yaw) {
  float m[4];
  m[0] = throttle - roll - pitch - yaw;
  m[1] = throttle - roll + pitch + yaw;
  m[2] = throttle + roll + pitch - yaw;
  m[3] = throttle + roll - pitch + yaw;

  for (int i = 0; i < 4; i++) {
    int us = (int)constrain(m[i], (float)PULSE_IDLE, (float)PULSE_HARD_CAP);
    writeMotor(i, us);
  }
}