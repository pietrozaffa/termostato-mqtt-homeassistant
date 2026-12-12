#pragma once
#include "Arduino.h"

// Server web finto: registra le route e permette ai test di "chiamarle".
class ESP8266WebServer {
 public:
  struct Resp { int code = 0; std::string type, body; };
  std::map<std::string, std::function<void()>> routes;
  Resp last;
  explicit ESP8266WebServer(int = 80) {}
  void on(const char* path, std::function<void()> fn) { routes[path] = fn; }
  void begin() {}
  void stop() {}
  void handleClient() {}
  void sendHeader(const char*, const char*) {}
  void send(int code, const char* type, const String& body) { last.code = code; last.type = type; last.body = body.c_str(); }
  void send(int code, const char* type, const char* body) { last.code = code; last.type = type; last.body = body; }
  void send_P(int code, const char* type, const char* body) { send(code, type, body); }
  // helper di test
  Resp get(const std::string& path) {
    last = Resp();
    auto it = routes.find(path);
    if (it == routes.end()) { last.code = 404; return last; }
    it->second();
    return last;
  }
};
