#include "ControlLink.h"
#include "NetworkManager.h"
#include "PacketParser.h"
#include "Telemetry.h"

static const unsigned long TELEMETRY_PERIOD_MS = 100;  
static const size_t MAX_LINE_LENGTH = 128;
static const int MAX_BYTES_PER_UPDATE = 200;  

void ControlLink::begin() {
  networkSetup();
}

void ControlLink::update(ControlState& state) {
  networkHandleConnection();

  if (!client || !client.connected()) {
    _line = "";
    return;
  }

  int budget = MAX_BYTES_PER_UPDATE;
  while (budget-- > 0 && client.available()) {
    int c = client.read();
    if (c < 0) break;

    if (c == '\n') {
      parseControlPacket(_line, state);
      _line = "";
    } else if (c != '\r') {
      if (_line.length() < MAX_LINE_LENGTH) {
        _line += (char)c;
      } else {
        _line = "";  
      }
    }
  }

  unsigned long now = millis();
  if (now - _lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    _lastTelemetryMs = now;
    sendTelemetry(client, state);
  }
}