#pragma once
#include "Arduino.h"
struct TinyGPSPlus {
  struct { bool isValid() { return false; } double lat() { return 0; } double lng() { return 0; } } location;
  struct { bool isValid() { return false; } uint32_t value() { return 0; } } satellites;
  struct { double meters() { return 0; } } altitude;
  bool encode(char) { return false; }
};
