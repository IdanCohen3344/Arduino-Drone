#include <Arduino.h>

#include "Config.h"
#include "ControlState.h"
#include "ControlLink.h"
#include "FailSafe.h"
#include "Imu.h"
#include "AttitudeEstimator.h"
#include "Motors.h"
#include "FlightController.h"
#include "EscCalibrator.h"

static Imu               imu;
static AttitudeEstimator attitude;
static Motors            motors;
static FlightController  flight(motors);
static ControlLink       controlLink;
static ControlState      state;

static uint32_t loopTimer = 0;

static void haltForever(const char* msg) {
  Serial.println(msg);
  motors.stop();                 // the Servo timers keep sending 1000us
  while (true) delay(100);
}

#if DEBUG_PRINT_MOTORS
static void printMotors(unsigned long periodMs) {
  static unsigned long last = 0;
  unsigned long now = millis();
  if (now - last < periodMs) return;
  last = now;
  Serial.print("Motors:");
  for (int i = 0; i < 4; i++) {
    Serial.print(" M"); Serial.print(i + 1);
    Serial.print("=");  Serial.print(motors.output(i));
  }
  Serial.println();
}
#endif

#if DEBUG_PRINT_TIMING
static void printTiming(float dt) {
  static float maxDt = 0;
  static uint16_t loops = 0;
  static unsigned long last = 0;
  loops++;
  if (dt > maxDt) maxDt = dt;
  unsigned long now = millis();
  if (now - last < 1000) return;
  last = now;
  Serial.print("Loop max: ");
  Serial.print(maxDt * 1000.0f, 1);
  Serial.print(" ms, loops/s: ");
  Serial.println(loops);
  maxDt = 0;
  loops = 0;
}
#endif

void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 2000) {}   // wait for the USB serial, but not forever

  Serial.println("=== Drone flight controller ===");

#if ESC_CALIBRATION_MODE
  motors.attach();
  motors.stop();
  EscCalibrator calibrator(motors);
  calibrator.run();
  haltForever("ESC calibration finished. Set ESC_CALIBRATION_MODE to 0 and re-upload.");
#endif

  // 1) Motors first: ESCs get 1000us from the very start and arm while everything else boots.
  motors.begin();

  // 2) IMU + starting angle
  Serial.println("Keep the drone STILL and LEVEL - calibrating IMU...");
  if (!imu.begin()) {
    haltForever("MPU6050 not responding or drone moved during calibration. Halting.");
  }
  attitude.begin(imu);
  Serial.print("IMU ready. Start angle: roll=");
  Serial.print(attitude.roll(), 1);
  Serial.print(" pitch=");
  Serial.println(attitude.pitch(), 1);

  // 3) WiFi access point + TCP server (blocking, halts on failure)
  controlLink.begin();

  Serial.println("Ready.");
  loopTimer = micros();
}

void loop() {
  // ---- fixed 250Hz tick ----
  while (micros() - loopTimer < LOOP_TIME_US) {}
  uint32_t nowUs = micros();
  float dt = (nowUs - loopTimer) * 1e-6f;   // real elapsed time, used by Kalman + PID
  loopTimer = nowUs;

  // ---- 1. sensors -> absolute angle ----
  if (imu.update()) {
    attitude.update(imu, dt);
  }

  static uint32_t lastNetUs = 0;
  if (nowUs - lastNetUs >= NET_PERIOD_US) {
    lastNetUs = nowUs;
    controlLink.update(state);
  }

  // ---- 3. safety, then control ----
  applySafetyLogic(state);
  flight.update(state, imu, attitude, dt);

  // ---- 4. debug ----
#if DEBUG_PRINT_ANGLES
  attitude.printAngles(imu, 100);
#endif
#if DEBUG_PRINT_RATES
  imu.printRates(100);
#endif
#if DEBUG_PRINT_MOTORS
  printMotors(100);
#endif
#if DEBUG_PRINT_TIMING
  printTiming(dt);
#endif
}
