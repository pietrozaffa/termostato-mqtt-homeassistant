#pragma once
#include "Wire.h"

#define SSD1306_SWITCHCAPVCC 0x02
#define SSD1306_SETCONTRAST  0x81
#define SSD1306_WHITE 1

// Registra il testo disegnato: "frame" = contenuto dell'ultimo display().
class Adafruit_SSD1306 {
 public:
  std::string text, frame;
  int contrast = -1;
  int lastCmd = -1;
  Adafruit_SSD1306(int, int, TwoWire*, int) {}
  bool begin(int, int, bool = true, bool = true) { return true; }
  void ssd1306_command(uint8_t c) { if (lastCmd == SSD1306_SETCONTRAST) contrast = c; lastCmd = c; }
  void clearDisplay() { text.clear(); }
  void display() { frame = text; }
  void setTextColor(int) {}
  void setTextSize(int) {}
  void setCursor(int, int) { text += '|'; }
  void print(const char* s) { text += s; }
  void print(char c) { text += c; }
  void print(int v) { text += std::to_string(v); }
  void print(unsigned v) { text += std::to_string(v); }
  void print(unsigned char v) { text += std::to_string(v); }
  void drawRect(int, int, int, int, int) {}
  void fillRect(int, int, int, int, int) {}
  void drawLine(int, int, int, int, int) {}
  void drawCircle(int, int, int, int) {}
  void fillCircle(int, int, int, int) {}
  void drawBitmap(int, int, const uint8_t*, int, int, int) {}
  void getTextBounds(const char* s, int16_t, int16_t, int16_t* x, int16_t* y, uint16_t* w, uint16_t* h) {
    *x = 0; *y = 0; *w = (uint16_t)(strlen(s) * 18); *h = 21;
  }
};
