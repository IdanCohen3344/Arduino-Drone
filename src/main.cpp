// #include <WiFiS3.h>
// #include "ControlState.h"
// #include "NetworkManager.h"
// #include "PacketParser.h"
// #include "FailSafe.h"
// #include "Telemetry.h"
#include <Arduino.h>
#include <Servo.h>

const uint8_t ESC_PINS[4] = {2, 3, 4, 5};
 
const bool MOTOR_ENABLED[4] = {true, true, true, true};
 
const int PULSE_STOP     = 1000;  
const int SPIN_PULSE_US  = 1100;   
const int PULSE_HARD_CAP = 1200;   
const unsigned long ARM_TIME_MS    = 3000;
const unsigned long START_DELAY_MS = 5000;
const unsigned long RAMP_TIME_MS   = 3000;
const unsigned long RUN_TIME_MS    = 5000;
 
static_assert(SPIN_PULSE_US <= PULSE_HARD_CAP, "SPIN_PULSE_US above hard cap");
 
Servo esc[4];
 
void writeAll(int us) {
  for (int i = 0; i < 4; i++) {
    esc[i].writeMicroseconds(MOTOR_ENABLED[i] ? us : PULSE_STOP);
  }
}
 
void holdFor(int us, unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0  < ms) { 
    writeAll(us);
    delay(20);
  }
}
 
void ramp(int fromUs, int toUs, unsigned long ms) {
  unsigned long t0 = millis();
  unsigned long now;
  while ((now = millis() - t0) < ms) {
    writeAll(fromUs + (long)(toUs - fromUs) * (long)now / (long)ms);
    delay(20);
  }
  writeAll(toUs);
}

// static const unsigned long TELEMETRY_INTERVAL_MS = 100; // 10 Hz
// static unsigned long lastTelemetryMillis = 0;

// ControlState controlState;
// unsigned long packetsReceived = 0;
// unsigned long packetsRejected = 0;

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 0; i < 4; i++) {
    esc[i].attach(ESC_PINS[i], 1000, 2000);
    esc[i].writeMicroseconds(PULSE_STOP);
  }
 
  holdFor(PULSE_STOP, ARM_TIME_MS);
 
  unsigned long t0 = millis();
  while (millis() - t0 < START_DELAY_MS) {
    digitalWrite(LED_BUILTIN, (millis() / 250) % 2);
    writeAll(PULSE_STOP);
    delay(20);
  }
  digitalWrite(LED_BUILTIN, HIGH);   
 
  ramp(PULSE_STOP, SPIN_PULSE_US, RAMP_TIME_MS);
  holdFor(SPIN_PULSE_US, RUN_TIME_MS);
 
  ramp(SPIN_PULSE_US, PULSE_STOP, 1500);
  digitalWrite(LED_BUILTIN, LOW);
//   Serial.begin(115200);
//   delay(1500);

//   Serial.println();
//   Serial.println("=== DroneController - Arduino UNO R4 WiFi ===");

//   networkSetup();
 }

void loop() {
   writeAll(PULSE_STOP);  
  delay(20);
  // networkHandleConnection();

  // if (client && client.connected()) {
  //   while (client.available() > 0) {
  //     String line = client.readStringUntil('\n');
  //     line.trim();
  //     if (line.length() == 0) continue;

  //     ControlState parsed;
  //     if (parseControlPacket(line, parsed)) {
  //       controlState = parsed;
  //       applySafetyLogic(controlState);
  //       packetsReceived++;

  //       Serial.print("OK  SEQ=");
  //       Serial.print(controlState.seq);
  //       Serial.print(" T=");
  //       Serial.print(controlState.throttle);
  //       Serial.print(" Y=");
  //       Serial.print(controlState.yaw);
  //       Serial.print(" P=");
  //       Serial.print(controlState.pitch);
  //       Serial.print(" R=");
  //       Serial.print(controlState.roll);
  //       Serial.print(" A=");
  //       Serial.print(controlState.armed);
  //       Serial.print(" ES=");
  //       Serial.println(controlState.emergencyStop);
  //     } else {
  //       packetsRejected++;
  //       Serial.print("REJECTED: ");
  //       Serial.println(line);
  //     }
  //   }
  // }

 
  // applySafetyLogic(controlState);

  // if (client && client.connected()) {
  //   unsigned long now = millis();
  //   if (now - lastTelemetryMillis >= TELEMETRY_INTERVAL_MS) {
  //     lastTelemetryMillis = now;
  //     sendTelemetry(client, controlState);
  //   }
  // }


}