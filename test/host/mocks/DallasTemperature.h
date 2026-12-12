#pragma once
#include "OneWire.h"
#define DEVICE_DISCONNECTED_C -127
extern float g_sensorRaw;   // valore restituito dalla prossima lettura
class DallasTemperature {
 public:
  int requests = 0;
  explicit DallasTemperature(OneWire*) {}
  void begin() {}
  void setWaitForConversion(bool) {}
  void requestTemperatures() { requests++; }
  float getTempCByIndex(int) { return g_sensorRaw; }
};
