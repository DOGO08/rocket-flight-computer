// OLED arayuzu: acilis ekrani, seri tus menusu ve ucus ekrani.
// Tuslar (seri monitorden): '+' / '*' yukari-artir, '-' / '/' asagi-azalt, Enter onay.
#pragma once
#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include "config.h"
#include "flight_logic.h"

typedef void (*IdleFn)();

namespace ui {

// timeout_ms = 0 -> sonsuz bekle. Zaman asimida 0 dondurur.
static inline char waitKey(IdleFn idle, uint32_t timeout_ms = 0) {
  uint32_t t0 = millis();
  while (true) {
    if (idle) idle();                                   // bekleme sirasinda GPS tamponu bosalsin
    if (Serial.available()) {
      char c = Serial.read();
      if (c == '\r') c = '\n';
      if (c == '+' || c == '-' || c == '*' || c == '/' || c == '\n') {
        delay(5);
        while (Serial.available() && (Serial.peek() == '\n' || Serial.peek() == '\r')) Serial.read();
        return c;
      }
    }
    if (timeout_ms && (uint32_t)(millis() - t0) > timeout_ms) return 0;
  }
}

static inline void bootScreen(Adafruit_SH1106G& d) {
  d.clearDisplay(); d.setTextColor(SH110X_WHITE); d.setTextSize(1);
  d.drawRect(2, 2, 124, 60, SH110X_WHITE);
  d.setCursor(28, 8);  d.print(F("UCUS KONTROL"));
  d.setCursor(31, 16); d.print(F("BILGISAYARI"));
  d.drawLine(10, 25, 118, 25, SH110X_WHITE);
  d.setCursor(8, 30);  d.print(F("SURUM ")); d.print(F(FW_VERSION));
  d.display(); delay(700);
}

// Menu. Sure dolarsa 'defaultIdx' secilir (kartta seri baglanti yoksa ucus acilir).
static inline int menu(Adafruit_SH1106G& d, IdleFn idle, const char* title, const char* const* opts,
                       int n, int defaultIdx, uint32_t timeout_ms) {
  int sel = defaultIdx;
  while (true) {
    d.clearDisplay(); d.setTextSize(1);
    d.fillRect(0, 0, 128, 12, SH110X_WHITE); d.setTextColor(SH110X_BLACK);
    d.setCursor(2, 2); d.print(title);
    for (int i = 0; i < n; i++) {
      int y = 14 + i * 10;
      if (i == sel) { d.fillRect(2, y - 1, 124, 9, SH110X_WHITE); d.setTextColor(SH110X_BLACK); }
      else d.setTextColor(SH110X_WHITE);
      d.setCursor(6, y); d.print(opts[i]);
    }
    d.display();
    char c = waitKey(idle, timeout_ms);
    if (c == 0) return defaultIdx;
    timeout_ms = 0;                                     // ilk tustan sonra zaman asimi yok
    if (c == '-' || c == '/') sel = (sel + 1) % n;
    if (c == '+' || c == '*') sel = (sel - 1 + n) % n;
    if (c == '\n') return sel;
  }
}

static inline bool yesNo(Adafruit_SH1106G& d, IdleFn idle, const char* title, bool val) {
  while (true) {
    d.clearDisplay(); d.setTextColor(SH110X_WHITE);
    d.setCursor(0, 0); d.print(title);
    if (val) d.fillRect(15, 30, 40, 20, SH110X_WHITE); else d.drawRect(15, 30, 40, 20, SH110X_WHITE);
    d.setTextColor(val ? SH110X_BLACK : SH110X_WHITE); d.setCursor(22, 36); d.print(F("EVET"));
    if (!val) d.fillRect(70, 30, 40, 20, SH110X_WHITE); else d.drawRect(70, 30, 40, 20, SH110X_WHITE);
    d.setTextColor(!val ? SH110X_BLACK : SH110X_WHITE); d.setCursor(75, 36); d.print(F("HAYIR"));
    d.setTextColor(SH110X_WHITE); d.setCursor(0, 56); d.print(F("[*] Yon  [Enter] Onay"));
    d.display();
    char c = waitKey(idle);
    if (c == '*' || c == '/' || c == '+' || c == '-') val = !val;
    if (c == '\n') return val;
  }
}

static inline float readFloat(Adafruit_SH1106G& d, IdleFn idle, const char* title, float val,
                              float minV, float maxV, float step) {
  while (true) {
    d.clearDisplay(); d.setTextColor(SH110X_WHITE);
    d.setCursor(0, 0); d.print(title);
    d.setTextSize(2); d.setCursor(30, 16); d.print(val, 2); d.setTextSize(1);
    int bar = (int)(120.0f * (val - minV) / (maxV - minV));
    d.drawRect(4, 38, 120, 10, SH110X_WHITE); d.fillRect(4, 38, bar, 10, SH110X_WHITE);
    d.setCursor(0, 56); d.print(F("[-] Azalt  [+] Artir")); d.display();
    char c = waitKey(idle);
    if (c == '+' || c == '*') { val += step; if (val > maxV) val = maxV; }
    if (c == '-' || c == '/') { val -= step; if (val < minV) val = minV; }
    if (c == '\n') return val;
  }
}

static inline void message(Adafruit_SH1106G& d, const char* l1, const char* l2 = nullptr, const char* l3 = nullptr) {
  d.clearDisplay(); d.setTextColor(SH110X_WHITE); d.setTextSize(1);
  d.drawRoundRect(0, 0, 128, 64, 3, SH110X_WHITE);
  d.setCursor(8, 14); d.print(l1);
  if (l2) { d.setCursor(8, 28); d.print(l2); }
  if (l3) { d.setCursor(8, 42); d.print(l3); }
  d.display();
}

struct Status {
  char modeChar; const fc::FlightLogic* L; float pressure_pa;
  bool gps_ok, sd_ok, lora_ok, imu_ok, baro_ok, drogue, mainc; int sats; bool sim;
};

static inline void strike(Adafruit_SH1106G& d, int x0, int x1, bool bad) {
  if (bad) d.drawLine(x0, 0, x1, 8, SH110X_WHITE);
}

static inline void drawMain(Adafruit_SH1106G& d, const Status& s) {
  const fc::FlightLogic& L = *s.L;
  d.clearDisplay(); d.setTextSize(1); d.setTextColor(SH110X_WHITE);
  d.drawRoundRect(0, 0, 58, 10, 2, SH110X_WHITE);
  d.setCursor(3, 1); d.print(s.sim ? 'S' : s.modeChar); d.print('|'); d.print(fc::STATE_NAMES[L.state]);
  d.setCursor(62, 1);  d.print(F("GPS")); strike(d, 60, 80, !s.gps_ok);
  d.setCursor(86, 1);  d.print(F("SD"));  strike(d, 84, 98, !s.sd_ok);
  d.setCursor(106, 1); d.print(F("LR"));  strike(d, 104, 118, !s.lora_ok);
  d.drawLine(0, 10, 128, 10, SH110X_WHITE);

  d.setCursor(0, 13);  d.print(F("Irt:")); d.print(L.rel_alt, 1);
  d.setCursor(64, 13); d.print(F("Max:")); d.print(L.max_alt, 1);
  d.setCursor(0, 21);  d.print(F("Hiz:")); d.print(L.velocity, 1);
  d.setCursor(64, 21); d.print(F("Prs:")); d.print(s.pressure_pa / 100.0f, 0);
  d.setCursor(0, 29);  d.print(F("G  :")); d.print(L.total_g, 2);
  d.setCursor(64, 29); d.print(F("aZ :")); d.print(L.signed_g, 2);
  d.setCursor(0, 37);  d.print(F("Pit:")); d.print(L.tilt_x, 1);
  d.setCursor(64, 37); d.print(F("Rol:")); d.print(L.tilt_y, 1);
  d.setCursor(0, 45);  d.print(F("B/A/T:")); d.print(L.baro_count); d.print('/'); d.print(L.accel_count); d.print('/'); d.print(L.beta_count);
  // Pyro durumu: ateslendiyse ters renk
  d.setCursor(80, 45);
  if (s.drogue) d.setTextColor(SH110X_BLACK, SH110X_WHITE);
  d.print(F("Drg")); d.setTextColor(SH110X_WHITE);
  d.setCursor(105, 45);
  if (s.mainc) d.setTextColor(SH110X_BLACK, SH110X_WHITE);
  d.print(F("Man")); d.setTextColor(SH110X_WHITE);
  d.setCursor(0, 53);  d.print(F("Apo:")); d.print(L.apogee_detected ? fc::APOGEE_REASON_NAMES[L.apogee_reason] : "-");
  d.setCursor(80, 53);
  if (!s.imu_ok || !s.baro_ok) d.print(s.baro_ok ? F("IMU HATA!") : F("BARO HATA!"));
  else { d.print(F("Slt:")); d.print(s.sats); }
  d.display();
}

}  // namespace ui
