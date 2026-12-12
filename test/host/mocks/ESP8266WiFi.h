#pragma once
#include "Arduino.h"

typedef enum { WL_IDLE_STATUS = 0, WL_CONNECTED = 3, WL_DISCONNECTED = 6 } wl_status_t;
enum { WIFI_STA = 1 };
enum { WIFI_NONE_SLEEP = 0 };

class IPAddress {
 public:
  String toString() const { return String("192.168.1.50"); }
};

// Volutamente SENZA disconnect(): sull'ESP8266 cancella le credenziali salvate.
// Se un giorno il firmware lo chiamasse, i test non compilerebbero più.
struct WiFiMock {
  wl_status_t st = WL_CONNECTED;
  int reconnects = 0;
  bool persistentFlag = true;
  wl_status_t status() { return st; }
  IPAddress localIP() { return IPAddress(); }
  int RSSI() { return -55; }
  void persistent(bool p) { persistentFlag = p; }
  void mode(int) {}
  void hostname(const char*) {}
  void setSleepMode(int) {}
  void setAutoReconnect(bool) {}
  void begin() {}
  void reconnect() { reconnects++; }
};
extern WiFiMock WiFi;

class WiFiClient {
 public:
  void setTimeout(unsigned long) {}
};
