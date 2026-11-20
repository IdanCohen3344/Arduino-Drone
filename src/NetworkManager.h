#ifndef NETWORK_MANAGER_H
#define NETWORK_MANAGER_H

#include <WiFiS3.h>

extern WiFiServer server;
extern WiFiClient client;


void networkSetup();


bool networkHandleConnection(bool recentlyActive);

#endif