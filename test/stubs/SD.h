#pragma once
#include "Arduino.h"
#define FILE_WRITE 1
struct File {
  FILE* f = nullptr;
  operator bool() const { return f != nullptr; }
  size_t write(const uint8_t* b, size_t n) { return f ? fwrite(b, 1, n, f) : 0; }
  void flush() { if (f) fflush(f); }
  void close() { if (f) fclose(f); f = nullptr; }
};
struct SDClass {
  bool begin(int) { return true; }
  bool exists(const char* n) { FILE* t = fopen(n, "r"); if (t) fclose(t); return t != nullptr; }
  File open(const char* n, int) { File x; x.f = fopen(n, "a"); return x; }
};
extern SDClass SD;
