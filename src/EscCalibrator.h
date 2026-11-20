#ifndef ESC_CALIBRATOR_H
#define ESC_CALIBRATOR_H

#include <Arduino.h>
#include "Motors.h"


class EscCalibrator {
public:
  explicit EscCalibrator(Motors& motors) : _motors(motors) {}

  void run();

private:
  void holdFor(int us, unsigned long ms, const char* label);

  Motors& _motors;
};

#endif