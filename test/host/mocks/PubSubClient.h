#pragma once
#include "ESP8266WiFi.h"

struct MqttMsg { std::string topic, payload; bool retained; };

class PubSubClient {
 public:
  typedef std::function<void(char*, uint8_t*, unsigned int)> Callback;

  // stato ispezionabile dai test
  bool isConnected = false;
  bool connectOk = true;
  int connectAttempts = 0;
  std::string clientId, willTopic, willMsg, user;
  bool willRetain = false;
  std::vector<std::string> subs;
  std::vector<MqttMsg> published;
  std::map<std::string, std::string> retained;   // ultimo payload retained per topic
  Callback cb;

  explicit PubSubClient(WiFiClient&) {}
  void setServer(const char*, uint16_t) {}
  void setCallback(Callback c) { cb = c; }
  void setKeepAlive(uint16_t) {}
  void setSocketTimeout(uint16_t) {}
  bool setBufferSize(uint16_t) { return true; }
  bool connected() { return isConnected; }
  int state() { return isConnected ? 0 : -2; }
  bool connect(const char* id, const char* u, const char*, const char* wt, uint8_t, bool wr, const char* wm) {
    connectAttempts++;
    if (!connectOk) return false;
    clientId = id; user = u ? u : ""; willTopic = wt; willRetain = wr; willMsg = wm;
    isConnected = true;
    return true;
  }
  void disconnect() { isConnected = false; }
  bool loop() { return isConnected; }
  bool subscribe(const char* t, uint8_t = 0) { subs.push_back(t); return true; }
  bool publish(const char* t, const char* p, bool r = false) {
    published.push_back({ t, p, r });
    if (r) retained[t] = p;
    return true;
  }

  // helper di test: simula un messaggio in arrivo dal broker
  void inject(const char* topic, const char* payload) {
    std::string t(topic), p(payload);
    std::vector<uint8_t> buf(p.begin(), p.end());
    cb(&t[0], buf.data(), (unsigned)buf.size());
  }
  // ultimo payload pubblicato (retained o no) su un topic, "" se mai
  std::string last(const std::string& t) const {
    for (auto it = published.rbegin(); it != published.rend(); ++it) if (it->topic == t) return it->payload;
    return "";
  }
  int count(const std::string& t) const {
    int n = 0;
    for (auto& m : published) if (m.topic == t) n++;
    return n;
  }
};
