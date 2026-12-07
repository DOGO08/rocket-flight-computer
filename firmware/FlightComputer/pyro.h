// Pyro (parasut ateslemesi) kanali: sinyal PYRO_PULSE_MS sonra OTOMATIK kesilir.
// Eski surumde pin sonsuza dek HIGH kaliyordu (MOSFET / kablo / pil icin tehlikeli).
#pragma once
#include <Arduino.h>
#include "config.h"

class PyroChannel {
 public:
  void begin(uint8_t pin) { pin_ = pin; pinMode(pin_, OUTPUT); write(false); }

  // Simulasyonda false yap: durum mantigi calisir ama pin SURULMEZ.
  void setDriveEnabled(bool en) { drive_ = en; if (!en) write(false); }

  void fire(uint32_t now) {
    if (fired_) return;                   // bir kanal ucusta yalnizca bir kez ateslenir
    fired_ = true; on_ = true; start_ = now; write(true);
  }
  // Yalnizca "ateslendi" bayragini koyar, cikisi SURMEZ (reset sonrasi kurtarmada kullanilir).
  void markFired() { fired_ = true; }
  void update(uint32_t now) {
    if (on_ && (uint32_t)(now - start_) >= PYRO_PULSE_MS) { on_ = false; write(false); }
  }
  void reset() { on_ = false; fired_ = false; write(false); }

  bool fired() const { return fired_; }   // ekranda gosterilir
  bool outputOn() const { return on_; }

 private:
  void write(bool on) {
    if (!drive_) { digitalWrite(pin_, PYRO_ACTIVE_HIGH ? LOW : HIGH); return; }
    digitalWrite(pin_, (on == (PYRO_ACTIVE_HIGH != 0)) ? HIGH : LOW);
  }
  uint8_t pin_ = 0; bool drive_ = true, fired_ = false, on_ = false; uint32_t start_ = 0;
};
