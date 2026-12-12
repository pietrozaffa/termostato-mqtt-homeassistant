#pragma once
#include "Arduino.h"

typedef enum { WL_IDLE_STATUS = 0, WL_CONNECTED = 3, WL_DISCONNECTED = 6 } wl_status_t;
enum { WIFI_STA = 1 };
enum { WIFI_NONE_SLEEP = 0 };

class IPAddress {
 public:
  explicit IPAddress(const std::string& s = "192.168.1.50") : s_(s) {}
  String toString() const { return String(s_); }
 private:
  std::string s_;
};

// Volutamente SENZA disconnect(): sull'ESP8266 cancella le credenziali salvate.
// Se un giorno il firmware lo chiamasse, i test non compilerebbero più.
struct WiFiMock {
  wl_status_t st = WL_CONNECTED;
  int reconnects = 0;
  bool persistentFlag = true;
  wl_status_t status() { return st; }
  std::string ip = "192.168.1.50";
  IPAddress localIP() { return IPAddress(ip); }
  int RSSI() { return -55; }
  std::string ssid = "WiFi-Casa";
  String SSID() { return String(ssid); }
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
