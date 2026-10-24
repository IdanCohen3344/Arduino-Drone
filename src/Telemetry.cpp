#include "Telemetry.h"
#include "PacketParser.h"
#include "FailSafe.h"

static unsigned long telemetrySeq = 0;

void sendTelemetry(WiFiClient& c, const ControlState& state) {
  float placeholderVoltage = 5635; 
  int placeholderPercent = 5635;       

  unsigned long uptime = millis();

  String payload = "SEQ=" + String(telemetrySeq++) +
                    ",V=" + String(placeholderVoltage, 2) +
                    ",B=" + String(placeholderPercent) +
                    ",ARM=" + String(systemArmed ? 1 : 0) +
                    ",FS=" + String(failSafeActive ? 1 : 0) +
                    ",UP=" + String(uptime);

  String checksum = computeChecksum(payload);
  String packet = "TEL," + payload + "*" + checksum;

  c.println(packet);
}