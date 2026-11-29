#include "PacketParser.h"

String computeChecksum(const String& payload) {
  uint8_t checksum = 0;
  for (size_t i = 0; i < payload.length(); i++) {
    checksum ^= (uint8_t)payload[i];
  }
  char buf[3];
  sprintf(buf, "%02X", checksum);
  return String(buf);
}


static bool extractIntField(const String& payload, const char* key, long& outValue) {
  String searchKey = String(key) + "=";
  int keyIndex = payload.indexOf(searchKey);
  if (keyIndex == -1) return false;

  int valueStart = keyIndex + searchKey.length();
  int valueEnd = payload.indexOf(',', valueStart);
  if (valueEnd == -1) valueEnd = payload.length();

  String valueStr = payload.substring(valueStart, valueEnd);
  if (valueStr.length() == 0) return false;

  for (size_t i = 0; i < valueStr.length(); i++) {
    char c = valueStr[i];
    if (!isDigit(c) && !(i == 0 && c == '-')) return false;
  }

  outValue = valueStr.toInt();
  return true;
}

bool parseControlPacket(const String& line, ControlState& outState) {
  if (!line.startsWith("CTRL,")) return false;

  int starIndex = line.lastIndexOf('*');
  if (starIndex == -1) return false;

  String payload = line.substring(5, starIndex);
  String receivedChecksum = line.substring(starIndex + 1);
  receivedChecksum.trim();

  String expectedChecksum = computeChecksum(payload);
  if (receivedChecksum != expectedChecksum) {
    return false;
  }

  long seq, t, y, p, r, a, es;
  if (!extractIntField(payload, "SEQ", seq)) return false;
  if (!extractIntField(payload, "T", t)) return false;
  if (!extractIntField(payload, "Y", y)) return false;
  if (!extractIntField(payload, "P", p)) return false;
  if (!extractIntField(payload, "R", r)) return false;
  if (!extractIntField(payload, "A", a)) return false;
  if (!extractIntField(payload, "ES", es)) return false;

  if (t < 0 || t > 1000) return false;
  if (y < 0 || y > 1000) return false;
  if (p < 0 || p > 1000) return false;
  if (r < 0 || r > 1000) return false;
  if (a != 0 && a != 1) return false;
  if (es != 0 && es != 1) return false;

  outState.seq = (unsigned long)seq;
  outState.throttle = (int)t;
  outState.yaw = (int)y;
  outState.pitch = (int)p;
  outState.roll = (int)r;
  outState.armed = (a == 1);
  if (es == 1) {
    outState.emergencyStop = true;
  }
  outState.lastValidPacketMillis = millis();

  return true;
}