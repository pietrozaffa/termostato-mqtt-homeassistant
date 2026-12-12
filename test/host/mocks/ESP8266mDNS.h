#pragma once
#include "Arduino.h"
struct MDNSMock {
  bool begun = false; std::string host; int arduinoPort = 0; std::vector<std::string> services;
  bool begin(const char* h) { begun = true; host = h; return true; }
  void addService(const char* s, const char*, uint16_t) { services.push_back(s); }
  void enableArduino(uint16_t p, bool = false) { arduinoPort = p; }
  void update() {}
};
extern MDNSMock MDNS;
