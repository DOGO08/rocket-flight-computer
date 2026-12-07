// Tum FlightComputer.ino'yu BILGISAYARDA, sahte sensorlerle calistirir:
//   menu zaman asimi -> kalibrasyon -> ucus -> SD kaydi -> pyro darbeleri -> inis
// Sensorler OpenRocket verisinden uretilir (gurultulu). Kullanim:
//   firmware_sim normal            tam ucus (NORMAL mod, gercek sensor yolu)
//   firmware_sim sim               SIMULASYON modu (menuden secilir)
//   firmware_sim reset_a <ms>      <ms>'de "elektrik kesilir", EEPROM eeprom.bin'e yazilir
//   firmware_sim reset_b <ms>      eeprom.bin yuklenir, saat <ms>'den baslar, ucus biter
#include <random>
#include <string>
#include "Arduino.h"
#include "EEPROM.h"
#include "SD.h"
#include "MPU9250_asukiaaa.h"
#include "Adafruit_BMP280.h"
#include "flight_logic.h"
#include "sim_data.h"

uint64_t g_now_us = 0; uint8_t g_pin[64] = {0};
HardwareSerial Serial, Serial2, Serial6; TwoWire Wire; EEPROMClass EEPROM; SDClass SD;
static FILE* g_pins = nullptr;
void pinEdge(uint8_t p, uint8_t v) { if (g_pins) fprintf(g_pins, "%d,%d,%.3f\n", p, v, g_now_us / 1e6); }

// ---- sahte fiziksel dunya
static const uint32_t PAD_WAIT_MS = 30000;      // roket 30 s rampada bekler, sonra firlar
static fc::SimSource g_model; static bool g_model_ok = false;
static std::mt19937 g_rng(42); static std::normal_distribution<float> g_n(0, 1);
static void world(fc::SensorFrame& f) {
  if (!g_model_ok) { g_model.init(SIM_DATA, SIM_ROWS); g_model_ok = true; }
  uint32_t ms = (uint32_t)(g_now_us / 1000);
  float ts = ms > PAD_WAIT_MS ? (ms - PAD_WAIT_MS) * 0.001f : 0.0f;
  g_model.sample(ts, 0, f);
}
uint8_t MPU9250_asukiaaa::accelUpdate() { return 0; }
float MPU9250_asukiaaa::accelX() { return 0.03f * g_n(g_rng); }
float MPU9250_asukiaaa::accelZ() { return 0.03f * g_n(g_rng); }
float MPU9250_asukiaaa::accelY() { fc::SensorFrame f; world(f); return f.az + 0.03f * g_n(g_rng); }
float Adafruit_BMP280::readPressure() { fc::SensorFrame f; world(f); return f.pressure_pa + 4.0f * g_n(g_rng); }
float Adafruit_BMP280::readTemperature() { return 21.5f; }

#include "../firmware/FlightComputer/FlightComputer.ino"

int main(int argc, char** argv) {
  std::string sc = argc > 1 ? argv[1] : "normal";
  uint32_t arg = argc > 2 ? (uint32_t)atol(argv[2]) : 0;
  Serial.sink = fopen("serial.txt", "w"); Serial2.sink = fopen("lora.txt", "w");
  setvbuf(Serial.sink, nullptr, _IOLBF, 0);
  g_pins = fopen("pins.csv", "a");
  if (sc == "sim") {                                          // menu: 4 kez asagi, sonra Enter -> SIMULASYON
    uint64_t t = 1000000; for (char c : std::string("----\n")) { Serial.in.push_back({t, c}); t += 300000; }
  }
  if (sc == "reset_b") {
    g_now_us = (uint64_t)arg * 1000;
    FILE* e = fopen("eeprom.bin", "rb"); if (e) { fread(EEPROM.mem, 1, sizeof(EEPROM.mem), e); fclose(e); }
    g_pin[LED_PIN] = 0;
  }
  uint32_t stop = (sc == "reset_a") ? arg : (sc == "sim" ? 120000 : 345000);
  setup();
  while (g_now_us / 1000 < stop) loop();
  if (sc == "reset_a") { FILE* e = fopen("eeprom.bin", "wb"); fwrite(EEPROM.mem, 1, sizeof(EEPROM.mem), e); fclose(e); }
  fprintf(stderr, "bitti: sanal sure %.1f s, son durum %s\n", g_now_us / 1e6, STATE_NAMES[logic.state]);
  return 0;
}
