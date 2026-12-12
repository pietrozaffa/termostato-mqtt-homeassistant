// Print minimale (come quello del core Arduino) per compilare sul PC la vera
// libreria Adafruit GFX: il display dei test disegna pixel veri.
#pragma once
#include "Arduino.h"

class __FlashStringHelper;

class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t c) = 0;
  size_t write(const char* s) { size_t n = 0; while (*s) n += write((uint8_t)*s++); return n; }
  size_t write(const uint8_t* b, size_t n) { size_t k = n; while (n--) write(*b++); return k; }
  void print(const char* s) { write(s); }
  void print(const String& s) { write(s.c_str()); }
  void print(char c) { write((uint8_t)c); }
  void print(unsigned char v) { num((long long)v); }
  void print(int v) { num(v); }
  void print(unsigned v) { num(v); }
  void print(long v) { num(v); }
  void print(unsigned long v) { num((long long)v); }
  void print(double v, int digits = 2) { char b[32]; snprintf(b, sizeof(b), "%.*f", digits, v); write(b); }
 private:
  void num(long long v) { write(std::to_string(v).c_str()); }
};
