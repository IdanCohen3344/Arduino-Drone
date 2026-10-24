#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <WiFiS3.h>
#include "ControlState.h"


void sendTelemetry(WiFiClient& c, const ControlState& state);

#endif