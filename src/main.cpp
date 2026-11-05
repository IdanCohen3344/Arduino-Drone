#include <Arduino.h>

#include "Config.h"
#include "Motors.h"

// #include "ControlState.h"
// #include "FailSafe.h"
// #include "Imu.h"
// #include "FlightController.h"
// #include "ControlLink.h"

// ControlState state;
Motors motors;
// Imu imu;
// FlightController flight(motors);
// ControlLink controlLink;

// static uint32_t loopTimer;

const int TEST_PULSE_US = 1100;           
const unsigned long START_DELAY_MS = 10000; 
const unsigned long RUN_TIME_MS = 5000;     

static unsigned long t0;

void setup() {
  Serial.begin(115200);

  motors.begin();  

  // if (!imu.begin()) {
  //   Serial.println("FATAL: MPU6050 not responding. Halting.");
  //   while (true) {
  //     motors.stop();
  //     delay(100);
  //   }
  // }

  // controlLink.begin();
  // loopTimer = micros();

  Serial.println("Ready. Connect battery now. Motors spin soon - NO PROPELLERS!");
  t0 = millis();
}

void loop() {
  // while (micros() - loopTimer < LOOP_TIME_US) {}
  // uint32_t now = micros();
  // float dt = (now - loopTimer) * 1e-6f;
  // loopTimer = now;

  // controlLink.update(state);
  // applySafetyLogic(state);
  // imu.update();
  // flight.update(state, imu, dt);

  // #if DEBUG_PRINT_RATES
  //   imu.printRates(100);
  // #endif

  unsigned long elapsed = millis() - t0;

  if (elapsed < START_DELAY_MS) {
    motors.stop();                                    
  } else if (elapsed < START_DELAY_MS + RUN_TIME_MS) {
    motors.run(TEST_PULSE_US, 0, 0, 0);               
  } else {
    motors.stop();                                    
  }

  delay(20);
}