#include "ControlLink.h"
#include "NetworkManager.h"
#include "PacketParser.h"
#include "Telemetry.h"
#include "Config.h"

static const unsigned long TELEMETRY_PERIOD_MS = 100;  
static const size_t MAX_LINE_LENGTH = 128;
static const int MAX_BYTES_PER_UPDATE = 512;

#if DEBUG_PRINT_TIMING
static uint32_t maxConnUs = 0, maxReadUs = 0, maxTelUs = 0;
static int maxBytes = 0;
static unsigned long lastReport = 0;
#endif

void ControlLink::begin() {
  networkSetup();
}

void ControlLink::update(ControlState& state) {
  unsigned long nowMs = millis();

#if DEBUG_PRINT_TIMING
  uint32_t t0 = micros();
#endif
  // The connection check costs round trips to the ESP32, so only do it while not
  // connected, or when no valid packet has arrived for a while (failsafe covers the gap).
  bool linkStale = (nowMs - state.lastValidPacketMillis) > 500;
  if (!_connected || (linkStale && nowMs - _lastConnCheckMs >= 1000)) {
    _lastConnCheckMs = nowMs;
    _connected = networkHandleConnection();
  }
#if DEBUG_PRINT_TIMING
  uint32_t t1 = micros();
  if (t1 - t0 > maxConnUs) maxConnUs = t1 - t0;
#endif

  state.linkConnected = _connected;
  if (!_connected) {
    _line = "";
    return;
  }
  state.linkConnected = true;

#if DEBUG_PRINT_TIMING
  uint32_t t2 = micros();
  int bytesRead = 0;
#endif
  uint8_t receiveBuffer[MAX_BYTES_PER_UPDATE];
  int available = client.available();
  int bytesToRead = available;
  if (bytesToRead > MAX_BYTES_PER_UPDATE) {
    bytesToRead = MAX_BYTES_PER_UPDATE;
  }
  int received = bytesToRead > 0 ? client.read(receiveBuffer, bytesToRead) : 0;
  for (int i = 0; i < received; ++i) {
    int c = receiveBuffer[i];
#if DEBUG_PRINT_TIMING
    bytesRead++;
#endif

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
#if DEBUG_PRINT_TIMING
  uint32_t t3 = micros();
  if (t3 - t2 > maxReadUs) maxReadUs = t3 - t2;
  if (bytesRead > maxBytes) maxBytes = bytesRead;
#endif

  unsigned long now = millis();
  if (TELEMETRY_ENABLED && now - _lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    _lastTelemetryMs = now;
#if DEBUG_PRINT_TIMING
    uint32_t t4 = micros();
#endif
    sendTelemetry(client, state);
#if DEBUG_PRINT_TIMING
    uint32_t t5 = micros();
    if (t5 - t4 > maxTelUs) maxTelUs = t5 - t4;
#endif
  }

#if DEBUG_PRINT_TIMING
  if (now - lastReport >= 1000) {
    lastReport = now;
    Serial.print("NET conn=");  Serial.print(maxConnUs / 1000.0f, 1);
    Serial.print("ms read=");   Serial.print(maxReadUs / 1000.0f, 1);
    Serial.print("ms tel=");    Serial.print(maxTelUs / 1000.0f, 1);
    Serial.print("ms bytes=");  Serial.println(maxBytes);
    maxConnUs = maxReadUs = maxTelUs = 0;
    maxBytes = 0;
  }
#endif
}