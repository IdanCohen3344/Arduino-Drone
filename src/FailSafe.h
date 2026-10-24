#ifndef FAIL_SAFE_H
#define FAIL_SAFE_H

#include <Arduino.h>
#include "ControlState.h"

extern bool systemArmed;
extern bool failSafeActive;


void applySafetyLogic(ControlState& state);

#endif