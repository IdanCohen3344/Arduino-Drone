#include "FailSafe.h"

bool systemArmed = false;
bool failSafeActive = false;

static const unsigned long FAILSAFE_TIMEOUT_MS = 250;

// After a fail-safe / emergency stop / forced disarm the drone must NOT re-arm by itself
// when the link comes back with ARM=1 still set: the app has to send ARM=0 first.
// Starts true so the drone never arms by itself right after boot.
static bool rearmBlocked = true;
static bool armRejectPrinted = false;

static void centerInputs(ControlState& state) {
  state.throttle = 0;
  state.yaw = 500;
  state.pitch = 500;
  state.roll = 500;
}

static void setDisarmed(const char* reason) {
  if (systemArmed) {
    Serial.print("<<< DISARMED: ");
    Serial.println(reason);
  }
  systemArmed = false;
}

void disarmSystem(const char* reason) {
  setDisarmed(reason);
  rearmBlocked = true;
}

void applySafetyLogic(ControlState& state) {
  unsigned long now = millis();
  unsigned long sinceLastPacket = now - state.lastValidPacketMillis;

  bool timedOut = !state.linkConnected || sinceLastPacket > FAILSAFE_TIMEOUT_MS;
  if (timedOut && !failSafeActive) {
    Serial.println("!!! FAIL-SAFE: no valid packets - forcing safe state");
  }
  failSafeActive = timedOut;

  if (state.emergencyStop || failSafeActive) {
    disarmSystem(state.emergencyStop ? "emergency stop" : "fail-safe");
    centerInputs(state);
    if (state.emergencyStop && !state.armed) {
      state.emergencyStop = false;
      rearmBlocked = false;
      armRejectPrinted = false;
    }
    return;
  }

  if (!state.armed) {
    setDisarmed("disarm command");
    rearmBlocked = false;        // ARM=0 seen -> arming is allowed again
    armRejectPrinted = false;
    return;
  }

  // The app asks for ARM=1
  if (!systemArmed && !rearmBlocked) {
    if (state.throttle <= 10) {
      systemArmed = true;
      armRejectPrinted = false;
      Serial.println(">>> ARMED");
    } else if (!armRejectPrinted) {
      armRejectPrinted = true;   // print once, not 250 times per second
      Serial.println("XXX ARM REJECTED - throttle not at zero");
    }
  }
}
