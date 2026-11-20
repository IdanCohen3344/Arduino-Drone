#ifndef FAIL_SAFE_H
#define FAIL_SAFE_H

#include <Arduino.h>
#include "ControlState.h"

extern bool systemArmed;
extern bool failSafeActive;


void applySafetyLogic(ControlState& state);

// Disarm immediately (IMU failure, tilt limit...). The app must send ARM=0 and
// then ARM=1 again before the drone can be re-armed.
void disarmSystem(const char* reason);

#endif
