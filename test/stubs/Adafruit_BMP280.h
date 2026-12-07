#pragma once
#include "Arduino.h"
struct Adafruit_BMP280 {
  enum { MODE_NORMAL }; enum { SAMPLING_X2, SAMPLING_X16 }; enum { FILTER_X16 }; enum { STANDBY_MS_1 };
  bool begin(uint8_t) { return true; }
  void setSampling(int, int, int, int, int) {}
  float readPressure(); float readTemperature();
};
