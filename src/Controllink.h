#ifndef CONTROL_LINK_H
#define CONTROL_LINK_H

#include <Arduino.h>
#include "ControlState.h"


class ControlLink {
public:
  void begin();
  void update(ControlState& state);

private:
  String _line;
  unsigned long _lastTelemetryMs = 0;
  bool _connected = false;
  unsigned long _lastConnCheckMs = 0;
};

#endif