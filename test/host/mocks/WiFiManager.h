#pragma once
#include "ESP8266WiFi.h"

class WiFiManagerParameter {
 public:
  explicit WiFiManagerParameter(const char*) {}
  WiFiManagerParameter(const char* id, const char*, const char* def, int, const char* = "") : id_(id), val_(def) {}
  const char* getValue() const { return val_.c_str(); }
  const char* getID() const { return id_.c_str(); }
  void setValueForTest(const char* v) { val_ = v; }
 private:
  std::string id_, val_;
};

class WiFiManager {
 public:
  bool wifiSaved = true;
  bool portalActive = false;
  int portalStarts = 0;
  int resets = 0;
  uint16_t portalTimeout = 0;
  std::string apName, apPass;
  std::vector<WiFiManagerParameter*> params;
  std::function<void()> saveParamsCb, saveConfigCb, preOtaCb;

  void addParameter(WiFiManagerParameter* p) { params.push_back(p); }
  void setMenu(const char**, uint8_t) {}
  void setTitle(const char*) {}
  void setClass(const char*) {}
  void setDebugOutput(bool) {}
  void setConfigPortalBlocking(bool) {}
  void setBreakAfterConfig(bool) {}
  void setConnectTimeout(int) {}
  void setSaveParamsCallback(std::function<void()> f) { saveParamsCb = f; }
  void setSaveConfigCallback(std::function<void()> f) { saveConfigCb = f; }
  void setPreOtaUpdateCallback(std::function<void()> f) { preOtaCb = f; }
  void setConfigPortalTimeout(uint16_t s) { portalTimeout = s; }
  bool startConfigPortal(const char* n, const char* p) { apName = n; apPass = p; portalActive = true; portalStarts++; return false; }
  bool process() { return false; }
  bool getConfigPortalActive() { return portalActive; }
  bool getWiFiIsSaved() { return wifiSaved; }
  void resetSettings() { resets++; wifiSaved = false; }
  WiFiManagerParameter* param(const char* id) {
    for (auto* p : params) if (p->getID() == std::string(id)) return p;
    return nullptr;
  }
};
