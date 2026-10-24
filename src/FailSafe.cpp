#include "FailSafe.h"

bool systemArmed = false;
bool failSafeActive = false;

static const unsigned long FAILSAFE_TIMEOUT_MS = 500;

void applySafetyLogic(ControlState& state) {
  unsigned long now = millis();
  unsigned long sinceLastPacket = now - state.lastValidPacketMillis;

  if (sinceLastPacket > FAILSAFE_TIMEOUT_MS) {
    if (!failSafeActive) {
      Serial.println("!!! FAIL-SAFE: no valid packets - forcing safe state");
    }
    failSafeActive = true;
  } else {
    failSafeActive = false;
  }

  if (state.emergencyStop) {
    systemArmed = false;
    state.throttle = 0;
    state.yaw = 500;
    state.pitch = 500;
    state.roll = 500;
    return;
  }

  if (failSafeActive) {
    systemArmed = false;
    state.throttle = 0;
    state.yaw = 500;
    state.pitch = 500;
    state.roll = 500;
    return;
  }

  if (state.armed && !systemArmed) {
    if (state.throttle <= 10) {
      systemArmed = true;
      Serial.println(">>> ARMED");
    } else {
      Serial.println("XXX ARM REJECTED - throttle not at zero");
    }
  }

  if (!state.armed && systemArmed) {
    systemArmed = false;
    Serial.println("<<< DISARMED");
  }
}