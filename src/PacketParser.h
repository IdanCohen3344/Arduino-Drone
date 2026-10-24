#ifndef PACKET_PARSER_H
#define PACKET_PARSER_H

#include <Arduino.h>
#include "ControlState.h"


String computeChecksum(const String& payload);


bool parseControlPacket(const String& line, ControlState& outState);

#endif