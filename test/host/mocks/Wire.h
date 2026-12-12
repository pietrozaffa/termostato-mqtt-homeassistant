#pragma once
#include "Arduino.h"
struct TwoWireMock { void begin(int, int) {} };
typedef TwoWireMock TwoWire;
extern TwoWireMock Wire;
