#include "NetworkManager.h"

static const char* AP_SSID = "DroneController";
static const char* AP_PASSWORD = "drone1234";
static const int AP_CHANNEL = 6;
static const int TCP_PORT = 5555;

WiFiServer server(TCP_PORT);
WiFiClient client;

static bool wasConnected = false;

void networkSetup() {
  Serial.println("Starting WiFi Access Point...");

  int status = WiFi.beginAP(AP_SSID, AP_PASSWORD, AP_CHANNEL);
  if (status != WL_AP_LISTENING) {
    Serial.println("FATAL: Failed to start Access Point. Halting.");
    while (true) {
      delay(1000);
    }
  }

  delay(2000); 

  IPAddress apIP = WiFi.localIP();
  Serial.print("Access Point started. SSID: ");
  Serial.println(AP_SSID);
  Serial.print("Arduino IP address: ");
  Serial.println(apIP);
  Serial.print("TCP port: ");
  Serial.println(TCP_PORT);
  Serial.println();

  server.begin();
  Serial.println("TCP server listening for a connection...");
}

bool networkHandleConnection() {
  bool isConnected = client && client.connected();   // one round trip instead of two
  if (!isConnected) {
    WiFiClient newClient = server.accept();
    if (newClient) {
      client = newClient;
      Serial.println(">>> Phone connected!");
      isConnected = true;
    }
  }
  if (wasConnected && !isConnected) {
    Serial.println("<<< Phone disconnected.");
  }
  wasConnected = isConnected;
  return isConnected;
}