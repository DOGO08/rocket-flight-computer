// SD kart ucus kaydi (Teensy 4.1 dahili SD yuvasi).
//  - CSV, FLT000.CSV, FLT001.CSV ... diye artan dosya adlari
//  - Halka tampon: kalkis algilandiginda ONCEKI ~1.3 saniye de dosyaya yazilir
//  - Belirli aralikla ve durum degisiminde flush (kart ucuste koparsa veri kalir)
#pragma once
#include <Arduino.h>
#include <SD.h>
#include <stdio.h>
#include "config.h"
#include "flight_logic.h"

struct LogFrame {
  uint32_t t_ms; uint8_t state; uint8_t flags;   // flags: bit0 drogue, bit1 main
  float rel_alt, raw_alt, vel, total_g, ax, ay, az, tilt, pressure, temp;
  int8_t baro_cnt, accel_cnt, beta_cnt; uint8_t sats;
  double lat, lon;
};

class FlightLogger {
 public:
  bool ok() const { return ok_; }
  const char* fileName() const { return name_; }

  bool begin(const char* header) {
#if LOG_ENABLED
    if (!SD.begin(BUILTIN_SDCARD)) return ok_ = false;
    for (int i = 0; i < 1000; i++) {
      snprintf(name_, sizeof(name_), "FLT%03d.CSV", i);
      if (!SD.exists(name_)) break;
    }
    file_ = SD.open(name_, FILE_WRITE);
    if (!file_) return ok_ = false;
    ok_ = true;
    print(header);
    print("t_ms,state,drogue,main,rel_alt_m,raw_alt_m,vel_ms,total_g,ax,ay,az,tilt_deg,"
          "pressure_pa,temp_c,baro_cnt,accel_cnt,beta_cnt,lat,lon,sats\n");
    file_.flush();
    return true;
#else
    (void)header; return ok_ = false;
#endif
  }

  // Her olcumde cagir: kare halka tampona girer (henuz dosyaya yazilmaz).
  void push(const LogFrame& f) {
    last_ = head_; ring_[head_] = f; written_[head_] = false;
    head_ = (head_ + 1) % LOG_RING_FRAMES;                  // head_ artik EN ESKI kareyi gosterir
  }
  // UCUSTA: en son kareyi hemen yaz.
  void writeLatest() { writeSlot(last_); }
  // RAMPADA: seyrek kayit icin EN ESKI (~1.3 s onceki) kareyi yaz. Yeni kareler tamponda
  // kalir; boylece kalkista hepsi sirali olarak dosyaya eklenebilir (dumpRing).
  void writeOldest() { writeSlot(head_); }

  // Kalkis / inis: tamponda yazilmamis ne varsa en eskiden yeniye yaz.
  void dumpRing() {
    for (int k = 0; k < LOG_RING_FRAMES; k++) writeSlot((head_ + k) % LOG_RING_FRAMES);
  }

  void event(uint32_t t_ms, const char* msg) {
    if (!ok_) return;
    char b[96]; int n = snprintf(b, sizeof(b), "#EVT,%lu,%s\n", (unsigned long)t_ms, msg);
    write(b, n); file_.flush(); last_flush_ = millis();
  }

  void service(uint32_t now_real) {
    if (ok_ && (uint32_t)(now_real - last_flush_) >= LOG_FLUSH_MS) { file_.flush(); last_flush_ = now_real; }
  }
  void close() { if (ok_) { file_.flush(); file_.close(); ok_ = false; } }

 private:
  void writeSlot(int i) {
    if (written_[i] || ring_[i].t_ms == 0) return;
    written_[i] = true; writeFrame(ring_[i]);
  }
  void writeFrame(const LogFrame& f) {
    if (!ok_) return;
    char b[220];
    int n = snprintf(b, sizeof(b),
      "%lu,%s,%d,%d,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.1f,%.0f,%.1f,%d,%d,%d,%.6f,%.6f,%u\n",
      (unsigned long)f.t_ms, fc::STATE_NAMES[f.state], f.flags & 1, (f.flags >> 1) & 1,
      f.rel_alt, f.raw_alt, f.vel, f.total_g, f.ax, f.ay, f.az, f.tilt, f.pressure, f.temp,
      f.baro_cnt, f.accel_cnt, f.beta_cnt, f.lat, f.lon, f.sats);
    write(b, n);
  }
  void print(const char* s) { write(s, (int)strlen(s)); }
  void write(const char* b, int n) {
    if (n <= 0) return;
    if (file_.write((const uint8_t*)b, (size_t)n) != (size_t)n) ok_ = false;   // yazma hatasi -> ekranda SD isareti kalkar
  }

  File file_; bool ok_ = false; char name_[16] = "";
  LogFrame ring_[LOG_RING_FRAMES]; bool written_[LOG_RING_FRAMES] = {false}; int head_ = 0, last_ = 0;
  uint32_t last_flush_ = 0;
};
