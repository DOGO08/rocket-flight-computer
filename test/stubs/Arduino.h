// Bilgisayarda derleme icin SAHTE Arduino/Teensy katmani (yalniz testler icindir).
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <string>
#include <deque>
#include <utility>

#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define PI 3.14159265358979f
#define F(x) (x)
#define BUILTIN_SDCARD 254
#define CORE_TEENSY 1

// ---- sanal saat: millis() her cagrida 50 us ilerler, delay() tam ilerletir
extern uint64_t g_now_us;
inline uint32_t millis() { g_now_us += 50; return (uint32_t)(g_now_us / 1000); }
inline void delay(uint32_t ms) { g_now_us += (uint64_t)ms * 1000; }

// ---- pinler: yukselen/dusen kenarlari kaydedilir (pyro darbe suresi testi)
extern uint8_t g_pin[64];
extern void pinEdge(uint8_t pin, uint8_t v);
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t p, uint8_t v) { if (g_pin[p] != v) { g_pin[p] = v; pinEdge(p, v); } }
inline int digitalRead(uint8_t p) { return g_pin[p]; }

class Print {
 public:
  virtual void out(const char* s) = 0;
  size_t print(const char* s) { out(s); return strlen(s); }
  size_t print(char c) { char b[2] = {c, 0}; out(b); return 1; }
  size_t print(int v) { char b[24]; snprintf(b, 24, "%d", v); out(b); return 1; }
  size_t print(unsigned v) { char b[24]; snprintf(b, 24, "%u", v); out(b); return 1; }
  size_t print(long v) { char b[24]; snprintf(b, 24, "%ld", v); out(b); return 1; }
  size_t print(unsigned long v) { char b[24]; snprintf(b, 24, "%lu", v); out(b); return 1; }
  size_t print(double v, int d = 2) { char b[40]; snprintf(b, 40, "%.*f", d, v); out(b); return 1; }
  template <class T> size_t println(T v) { print(v); out("\n"); return 1; }
  template <class T> size_t println(T v, int d) { print(v, d); out("\n"); return 1; }
  size_t println() { out("\n"); return 1; }
};

class HardwareSerial : public Print {
 public:
  const char* name = "";
  FILE* sink = nullptr;
  std::deque<std::pair<uint64_t, char>> in;   // (en erken okunma zamani us, karakter)
  void begin(unsigned long) {}
  bool due() { return !in.empty() && in.front().first <= g_now_us; }
  int available() { g_now_us += 50; return due() ? 1 : 0; }   // yoklama da zaman gecirir
  int read() { if (!due()) return -1; char c = in.front().second; in.pop_front(); return c; }
  int peek() { return due() ? in.front().second : -1; }
  int availableForWrite() { return 512; }
  void addMemoryForWrite(void*, size_t) {}
  size_t write(const uint8_t* b, size_t n) { if (sink) fwrite(b, 1, n, sink); return n; }
  void out(const char* s) { if (sink) fputs(s, sink); }
  operator bool() { return true; }
};
extern HardwareSerial Serial, Serial2, Serial6;
