#pragma once
#include "Arduino.h"

typedef enum { OTA_AUTH_ERROR, OTA_BEGIN_ERROR, OTA_CONNECT_ERROR, OTA_RECEIVE_ERROR, OTA_END_ERROR } ota_error_t;

struct ArduinoOTAMock {
  bool begun = false;
  std::string host, pass;
  std::function<void()> startCb, endCb;
  std::function<void(unsigned int, unsigned int)> progressCb;
  std::function<void(ota_error_t)> errorCb;
  void setHostname(const char* h) { host = h; }
  void setPassword(const char* p) { pass = p; }
  void onStart(std::function<void()> f) { startCb = f; }
  void onEnd(std::function<void()> f) { endCb = f; }
  void onProgress(std::function<void(unsigned int, unsigned int)> f) { progressCb = f; }
  void onError(std::function<void(ota_error_t)> f) { errorCb = f; }
  bool mdns = true;
  void begin(bool useMDNS = true) { begun = true; mdns = useMDNS; }
  void handle() {}
};
extern ArduinoOTAMock ArduinoOTA;
