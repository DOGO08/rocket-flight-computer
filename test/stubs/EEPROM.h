#pragma once
#include "Arduino.h"
struct EEPROMClass {
  uint8_t mem[256];
  template <class T> void put(int a, const T& v) { memcpy(mem + a, &v, sizeof(T)); }
  template <class T> void get(int a, T& v) { memcpy(&v, mem + a, sizeof(T)); }
};
extern EEPROMClass EEPROM;
