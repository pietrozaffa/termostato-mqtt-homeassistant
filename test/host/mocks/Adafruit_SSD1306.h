#pragma once
// Display dei test: sottoclasse della VERA Adafruit_GFX (compilata sul PC) con
// un framebuffer 128x32. Oltre ai pixel registra il testo scritto:
//   frame  = testo dell'ultimo display() ('|' a ogni setCursor)
//   pixels = pixel dell'ultimo display(), on = pannello acceso (comandi 0xAE/0xAF)
#include "Wire.h"
#include <Adafruit_GFX.h>

#define SSD1306_SWITCHCAPVCC 0x02
#define SSD1306_SETCONTRAST  0x81
#define SSD1306_DISPLAYOFF   0xAE
#define SSD1306_DISPLAYON    0xAF
#define SSD1306_BLACK 0
#define SSD1306_WHITE 1
#define SSD1306_INVERSE 2

class Adafruit_SSD1306 : public Adafruit_GFX {
 public:
  static const int W = 128, H = 32;
  std::string text, frame;
  std::vector<uint8_t> buf = std::vector<uint8_t>(W * H), pixels = std::vector<uint8_t>(W * H);
  int contrast = -1;
  int lastCmd = -1;
  bool on = true;
  int frames = 0;

  Adafruit_SSD1306(int w, int h, TwoWire*, int) : Adafruit_GFX(w, h) {}
  bool begin(int, int, bool = true, bool = true) { return true; }
  void ssd1306_command(uint8_t c) {
    if (lastCmd == SSD1306_SETCONTRAST) contrast = c;
    else if (c == SSD1306_DISPLAYOFF) on = false;
    else if (c == SSD1306_DISPLAYON)  on = true;
    lastCmd = c;
  }
  void drawPixel(int16_t x, int16_t y, uint16_t color) override {
    if (x < 0 || y < 0 || x >= W || y >= H) return;
    uint8_t& p = buf[y * W + x];
    p = color == SSD1306_INVERSE ? !p : (color ? 1 : 0);
  }
  void clearDisplay() override { text.clear(); std::fill(buf.begin(), buf.end(), 0); }
  void display() override { frame = text; pixels = buf; frames++; }
  void setCursor(int16_t x, int16_t y) { text += '|'; Adafruit_GFX::setCursor(x, y); }
  size_t write(uint8_t c) override { text += (char)c; return Adafruit_GFX::write(c); }
  using Print::write;

  bool px(int x, int y) const { return x >= 0 && y >= 0 && x < W && y < H && pixels[y * W + x]; }
  int litPixels() const { int n = 0; for (uint8_t v : pixels) n += v; return n; }
  // Riquadro dei pixel accesi dell'ultimo frame (x0,y0,x1,y1), tutto -1 se vuoto.
  void bounds(int& x0, int& y0, int& x1, int& y1) const {
    x0 = y0 = 1 << 30; x1 = y1 = -1;
    for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) if (px(x, y)) {
      if (x < x0) x0 = x; if (y < y0) y0 = y; if (x > x1) x1 = x; if (y > y1) y1 = y;
    }
    if (x1 < 0) x0 = y0 = -1;
  }
};
