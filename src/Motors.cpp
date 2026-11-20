#include "Motors.h"
#include "Config.h"

void Motors::attach() {
  for (int i = 0; i < 4; i++) {
    _esc[i].attach(ESC_PINS[i], 1000, 2000);
  }
}

void Motors::begin() {
  attach();
  stop();  
  delay(ESC_ARM_TIME_MS);
}

void Motors::writeAllRaw(int us) {
  for (int i = 0; i < 4; i++) {
    writeMotor(i, us);
  }
}

void Motors::writeMotor(int index, int us) {
  int pulse = MOTOR_ENABLED[index] ? us : PULSE_STOP;
  _out[index] = pulse;
  _esc[index].writeMicroseconds(pulse);
}

void Motors::stop() {
  for (int i = 0; i < 4; i++) {
    writeMotor(i, PULSE_STOP);
  }
}

static inline bool isBad(float v) { return v != v; }   // NaN check

void Motors::run(float throttle, float roll, float pitch, float yaw) {
  // Never send a garbage pulse if a calculation went wrong
  if (isBad(throttle) || isBad(roll) || isBad(pitch) || isBad(yaw)) {
    stop();
    return;
  }

  float m[4];
  float highest = 0;
  for (int i = 0; i < 4; i++) {
    m[i] = throttle
           + MIX[i][0] * roll
           + MIX[i][1] * pitch
           + MIX[i][2] * yaw;
    if (i == 0 || m[i] > highest) highest = m[i];
  }

  // Keep authority at high throttle: if the strongest motor would pass the cap,
  // lower ALL motors by the same amount instead of clipping only that one.
  // Clipping one motor flattens the difference between the motors, which is
  // exactly the roll/pitch/yaw correction.
  if (highest > (float)PULSE_HARD_CAP) {
    float over = highest - (float)PULSE_HARD_CAP;
    for (int i = 0; i < 4; i++) m[i] -= over;
  }

  // Final safety clamp (idle floor, hard cap)
  for (int i = 0; i < 4; i++) {
    int us = (int)constrain(m[i], (float)PULSE_IDLE, (float)PULSE_HARD_CAP);
    writeMotor(i, us);
  }
}
