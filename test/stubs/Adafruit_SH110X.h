#pragma once
#include "Arduino.h"
#include "Wire.h"
#define SH110X_WHITE 1
#define SH110X_BLACK 0
struct Adafruit_SH1106G : public Print {
  Adafruit_SH1106G(int, int, TwoWire*, int) {}
  bool begin(uint8_t, bool) { return true; }
  void out(const char*) {}
  void clearDisplay() {} void display() {} void setTextSize(int) {}
  void setTextColor(int) {} void setTextColor(int, int) {} void setCursor(int, int) {}
  void drawRect(int, int, int, int, int) {} void fillRect(int, int, int, int, int) {}
  void drawRoundRect(int, int, int, int, int, int) {} void drawLine(int, int, int, int, int) {}
  void invertDisplay(bool) {}
};
