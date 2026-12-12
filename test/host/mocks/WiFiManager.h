#pragma once
#include "ESP8266WiFi.h"
#include "ESP8266WebServer.h"
#include <memory>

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
  bool portalActive = false;       // rete ESP_Config aperta
  bool webPortalActive = false;    // portale sull'IP di casa
  uint32_t portalStart = 0;
  int webStarts = 0, webStops = 0;
  std::vector<std::string> menu;
  const char* customMenu = nullptr;
  std::unique_ptr<ESP8266WebServer> server;
  std::function<void()> webCb;
  int portalStarts = 0;
  int resets = 0;
  uint16_t portalTimeout = 0;
  std::string apName, apPass;
  std::vector<WiFiManagerParameter*> params;
  std::function<void()> saveParamsCb, saveConfigCb, preOtaCb;

  void addParameter(WiFiManagerParameter* p) { params.push_back(p); }
  void setMenu(const char** m, uint8_t n) { menu.assign(m, m + n); }
  void setCustomMenuHTML(const char* h) { customMenu = h; }
  void setWebServerCallback(std::function<void()> f) { webCb = f; }
  void setAPClientCheck(bool) {}
  void newServer() { server.reset(new ESP8266WebServer(80)); if (webCb) webCb(); }
  void startWebPortal() { if (portalActive || webPortalActive) return; newServer(); webPortalActive = true; webStarts++; }
  void stopWebPortal() { webPortalActive = false; webStops++; server.reset(); }
  bool getWebPortalActive() { return webPortalActive; }
  bool stopConfigPortal() { portalActive = false; server.reset(); return true; }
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
  bool startConfigPortal(const char* n, const char* p) {
    if (portalActive) return false;
    apName = n; apPass = p; portalActive = true; portalStarts++; portalStart = millis(); newServer();
    return false;
  }
  // come la libreria: la rete ESP_Config si chiude da sola alla scadenza
  bool process() {
    if (portalActive && portalTimeout && millis() - portalStart >= (uint32_t)portalTimeout * 1000UL) stopConfigPortal();
    return false;
  }
  bool getConfigPortalActive() { return portalActive; }
  bool getWiFiIsSaved() { return wifiSaved; }
  void resetSettings() { resets++; wifiSaved = false; }
  WiFiManagerParameter* param(const char* id) {
    for (auto* p : params) if (p->getID() == std::string(id)) return p;
    return nullptr;
  }
};
