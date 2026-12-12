// Mock minimale del core Arduino/ESP8266 per i test "host" (girano sul PC).
// Il tempo è finto: millis() restituisce g_millis, delay() lo fa avanzare.
#pragma once

// Come sull'ESP8266: ARDUINO definito (serve alla vera Adafruit GFX). Le
// estensioni Arduino di ArduinoJson restano spente: i mock non hanno Stream.
#ifndef ARDUINO
#define ARDUINO 10819
#endif
#define ARDUINOJSON_ENABLE_ARDUINO_STRING 0
#define ARDUINOJSON_ENABLE_ARDUINO_STREAM 0
#define ARDUINOJSON_ENABLE_ARDUINO_PRINT 0
#define ARDUINOJSON_ENABLE_PROGMEM 0

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <string>
#include <vector>
#include <map>
#include <functional>

typedef uint8_t byte;

// glibc < 2.38 non ha strlcpy
#if defined(__GLIBC__) && !(__GLIBC__ > 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ >= 38))
inline size_t strlcpy(char* dst, const char* src, size_t size) {
  size_t n = strlen(src);
  if (size) { size_t c = n >= size ? size - 1 : n; memcpy(dst, src, c); dst[c] = '\0'; }
  return n;
}
#endif

// ---------------- tempo ----------------
extern uint32_t g_millis;
inline uint32_t millis() { return g_millis; }
inline void delay(uint32_t ms) { g_millis += ms; }

// ---------------- GPIO ----------------
#define HIGH 1
#define LOW  0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define CHANGE 3
#define IRAM_ATTR
#define PROGMEM

enum { D0 = 16, D1 = 5, D2 = 4, D3 = 0, D4 = 2, D5 = 14, D6 = 12, D7 = 13, D8 = 15 };

extern int g_pinIn[17];     // livello letto dagli ingressi (default HIGH = pull-up)
extern int g_pinOut[17];    // ultimo livello scritto sulle uscite (-1 = mai scritto)
extern int g_pinMode[17];

inline void pinMode(uint8_t p, uint8_t m) { g_pinMode[p] = m; }
inline int  digitalRead(uint8_t p) { return g_pinIn[p]; }
inline void digitalWrite(uint8_t p, uint8_t v) { g_pinOut[p] = v; }
#define GPIP(p) (g_pinIn[(p)] ? 1 : 0)
inline int digitalPinToInterrupt(int p) { return p; }
inline void attachInterrupt(int, void (*)(), int) {}
inline void noInterrupts() {}
inline void interrupts() {}

#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
#define F(s) (s)
#define radians(d) ((d) * M_PI / 180.0)

inline char* dtostrf(double v, signed char width, unsigned char prec, char* buf) {
  snprintf(buf, 32, "%*.*f", width, prec, v);   // il buffer del firmware è >= 12
  return buf;
}

inline void configTime(const char*, const char*) {}

// ---------------- String ----------------
class String {
 public:
  String(const char* s = "") : s_(s) {}
  String(const std::string& s) : s_(s) {}
  const char* c_str() const { return s_.c_str(); }
  unsigned int length() const { return (unsigned int)s_.size(); }
 private:
  std::string s_;
};

// ---------------- Serial ----------------
struct SerialMock {
  void begin(unsigned long) {}
  void println() {}
  void println(const char*) {}
  void print(const char*) {}
  void printf(const char*, ...) {}
};
extern SerialMock Serial;

// ---------------- ESP ----------------
struct EspMock {
  int restarts = 0;
  uint32_t getChipId() { return 0xABC123; }
  String getResetReason() { return String("Power On"); }
  uint32_t getFreeHeap() { return 30000; }
  void restart() { restarts++; }
};
extern EspMock ESP;
