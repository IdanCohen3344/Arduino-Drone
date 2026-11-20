#include "EscCalibrator.h"
#include "Config.h"

void EscCalibrator::holdFor(int us, unsigned long ms, const char* label) {
  unsigned long t0 = millis();
  unsigned long lastPrint = 0;

  Serial.println(label);

  while (millis() - t0 < ms) {
    _motors.writeAllRaw(us);

    unsigned long elapsed = millis() - t0;
    if (elapsed - lastPrint >= 1000 || elapsed == 0) {
      lastPrint = elapsed - (elapsed % 1000);
      Serial.print("  ");
      Serial.print((ms - elapsed) / 1000 + 1);
      Serial.println(" s left");
    }
    delay(20);
  }
}

void EscCalibrator::run() {
  Serial.println("=== ESC CALIBRATION ===");
  Serial.println("1. REMOVE ALL PROPELLERS");
  Serial.println("2. Battery must be DISCONNECTED now");
  Serial.println("To abort: unplug USB now.");

  holdFor(ESC_CAL_LOW_US, ESC_CAL_START_DELAY_MS, "[0] Starting soon...");

  holdFor(ESC_CAL_HIGH_US, ESC_CAL_HIGH_TIME_MS,
          "[1] MAX throttle (2000us). CONNECT BATTERY NOW (within first 5 s)");

  holdFor(ESC_CAL_LOW_US, ESC_CAL_LOW_TIME_MS,
          "[2] MIN throttle (1000us). Wait for confirmation beeps");

  _motors.stop();
  Serial.println("=== DONE. Disconnect battery, then power-cycle to test ===");
}