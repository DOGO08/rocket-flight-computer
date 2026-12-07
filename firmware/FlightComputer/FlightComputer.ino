/*
 ============================================================================
  UCUS KONTROL BILGISAYARI  --  Teensy 4.1
  Surum : 6.0.0
  Donanim: MPU9250 (ivme) + BMP280 (basinc/irtifa) + SH1106 OLED + GPS + LoRa + SD

  Dosya yapisi
    config.h        tum ayarlar (pinler, roket parametreleri, zamanlamalar)
    flight_logic.h  donanimdan bagimsiz ucus mantigi (PC'de test edilir)
    thresholds.h    mod bazli esikler
    pyro.h          zamanlayicili pyro kanali
    flight_log.h    SD kayit + halka tampon
    ui.h            OLED / menu
    sim_data.h      OpenRocket simulasyon verisi (tools/gen_sim_header.py uretir)

  5.0 -> 6.0 ozet: bkz. README.md "Neler degisti"
 ============================================================================
*/
#include <Wire.h>
#include <EEPROM.h>
#include <MPU9250_asukiaaa.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <TinyGPS++.h>

#include "config.h"
#include "flight_logic.h"
#include "thresholds.h"
#include "sim_data.h"
#include "pyro.h"
#include "flight_log.h"
#include "ui.h"

using namespace fc;

// ------------------------------------------------------------- Nesneler ----
Adafruit_SH1106G display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
TinyGPSPlus      gps;
MPU9250_asukiaaa mpu;
Adafruit_BMP280  bmp;

FlightLogic   logic;
SimSource     simSrc;
PyroChannel   pyroDrogue, pyroMain;
FlightLogger  logger;

FlightMode mode    = MODE_NORMAL;
bool       simMode = false;
bool imu_ok = false, baro_ok = false, sd_ok = false, lora_ok = true, gps_ok = false;
int  imu_fail_streak = 0;

// Zamanlayicilar (gercek zaman). Ucus mantigi "ucus saati" kullanir: sim'de sanal, gercekte millis().
uint32_t lastSensorMs = 0, lastOledMs = 0, lastPrintMs = 0, lastLoraMs = 0, lastLogMs = 0;
uint32_t lastTempMs = 0, ledLastMs = 0;
uint32_t simClockMs = 0;                         // sanal ucus saati (yalniz simulasyon)
const uint32_t SIM_PAD_WAIT_MS = 5000;           // sim: ilk 5 s rampada bekle

float lastTemp = 20.0f, lastPressure = 101325.0f, lastRawAlt = 0.0f;
static uint8_t loraTxBuf[512];                   // Teensy: LoRa yazmasi donanim tamponunu doldurup DONDURMASIN

// ------------------------------------------------- Ucus ici reset kurtarma ---
struct RecoveryRecord {
  uint32_t magic; uint8_t state, drogue, mainc, pad;
  float ground_alt, max_alt; uint32_t check;
};
static const uint32_t REC_MAGIC = 0xF11C0DE5;
static uint32_t recCheck(const RecoveryRecord& r) {
  uint32_t g, m; memcpy(&g, &r.ground_alt, 4); memcpy(&m, &r.max_alt, 4);
  return r.magic ^ (r.state * 0x01010101u) ^ ((uint32_t)r.drogue << 8) ^ ((uint32_t)r.mainc << 16) ^ g ^ (m * 3u);
}
static bool recoveryActive() { return RECOVERY_ENABLED && mode == MODE_NORMAL && !simMode; }
static void recoverySave() {
  if (!recoveryActive()) return;
  RecoveryRecord r = {REC_MAGIC, (uint8_t)logic.state, (uint8_t)logic.drogue_fired,
                      (uint8_t)logic.main_fired, 0, logic.ground_alt, logic.max_alt, 0};
  r.check = recCheck(r); EEPROM.put(0, r);
}
static void recoveryClear() { RecoveryRecord r = {0, 0, 0, 0, 0, 0, 0, 0}; EEPROM.put(0, r); }
static bool recoveryLoad(RecoveryRecord& r) {
  EEPROM.get(0, r);
  return r.magic == REC_MAGIC && r.check == recCheck(r) &&
         r.state >= STATE_BOOST && r.state <= STATE_LATE_DESCENT;
}

// ------------------------------------------------------------ Yardimcilar ---
void feedGPS() { while (GPS_PORT.available() > 0) gps.encode(GPS_PORT.read()); }

static inline uint32_t flightNow() { return simMode ? simClockMs : millis(); }

static float pressureToAltitude(float pa) {                 // Adafruit formuluyla ayni
  return 44330.0f * (1.0f - powf(pa / (BMP_SEA_LEVEL_HPA * 100.0f), 0.1903f));
}

// Gercek sensorlerden bir kare oku. Hata olursa NaN doner (mantik son iyi degeri kullanir).
void readRealSensors(SensorFrame& f, uint32_t nowReal) {
  if (mpu.accelUpdate() == 0) {
    f.ax = IMU_AX(mpu); f.ay = IMU_AY(mpu); f.az = IMU_AZ(mpu); imu_fail_streak = 0;
  } else {
    f.ax = f.ay = f.az = NAN; imu_fail_streak++;
  }
  imu_ok = imu_fail_streak < 10;

  float p = bmp.readPressure();                             // tek I2C islemi (+ icinde sicaklik)
  if (p == p && p > 30000.0f && p < 110000.0f) { lastPressure = p; lastRawAlt = pressureToAltitude(p); baro_ok = true; }
  else { lastRawAlt = NAN; baro_ok = false; }
  if ((uint32_t)(nowReal - lastTempMs) >= 500) { lastTempMs = nowReal; lastTemp = bmp.readTemperature(); }

  f.altitude_m = lastRawAlt; f.pressure_pa = lastPressure; f.temperature_c = lastTemp;
  f.tilt_override_deg = NAN;
}

// ----------------------------------------------------------- LED / olaylar --
static uint16_t ledPeriod(FlightState s) {
  switch (s) {
    case STATE_PAD: return 1000; case STATE_BOOST: return 100; case STATE_COAST: return 200;
    case STATE_LANDED: return 300;                           // bulma isareti
    default: return 1000;
  }
}
void updateLED(uint32_t now) {
  if ((uint32_t)(now - logic.state_entered_ms) < 1500 && !simMode && logic.state != STATE_LANDED) {
    digitalWrite(LED_PIN, HIGH); return;                     // durum degisince 1.5 s sabit yan
  }
  if ((uint32_t)(now - ledLastMs) >= ledPeriod(logic.state)) { ledLastMs = now; digitalWrite(LED_PIN, !digitalRead(LED_PIN)); }
}

void handleEvents(uint8_t ev, uint32_t nowReal, uint32_t fnow) {
  if (ev == EVT_NONE) return;
  // ONCE ateslemeyi baslat, SONRA yavas islemleri (EEPROM, SD) yap.
  if (ev & EVT_FIRE_DROGUE) pyroDrogue.fire(nowReal);
  if (ev & EVT_FIRE_MAIN)   pyroMain.fire(nowReal);
  if (ev & EVT_STATE_CHANGED) {
    char msg[64]; snprintf(msg, sizeof(msg), "STATE,%s,alt=%.1f,reason=%s", STATE_NAMES[logic.state],
                           logic.rel_alt, APOGEE_REASON_NAMES[logic.apogee_reason]);
    logger.event(fnow, msg);
    if (logic.state == STATE_BOOST) logger.dumpRing();       // kalkis oncesi kareleri de yaz
    if (logic.state == STATE_LANDED) { recoveryClear(); logger.dumpRing(); logger.close(); sd_ok = logger.ok(); }
    else recoverySave();
    Serial.print(F(">>> DURUM: ")); Serial.println(STATE_NAMES[logic.state]);
  }
}

// -------------------------------------------------------------- Telemetri ---
// Format (yer istasyonuyla uyumlu): ms,DURUM,sicaklik,irtifa,aX,aY,aZ,lat,lon,gpsAlt
void transmitLora() {
  char b[128]; int n;
  if (gps.location.isValid())
    n = snprintf(b, sizeof(b), "%lu,%s,%.1f,%.1f,%.2f,%.2f,%.2f,%.6f,%.6f,%.1f\n", (unsigned long)millis(),
                 STATE_NAMES[logic.state], lastTemp, logic.rel_alt, logic.f_ax, logic.f_ay, logic.f_az,
                 gps.location.lat(), gps.location.lng(), gps.altitude.meters());
  else
    n = snprintf(b, sizeof(b), "%lu,%s,%.1f,%.1f,%.2f,%.2f,%.2f,NO_FIX,NO_FIX,0.0\n", (unsigned long)millis(),
                 STATE_NAMES[logic.state], lastTemp, logic.rel_alt, logic.f_ax, logic.f_ay, logic.f_az);
  if (n <= 0) return;
  if (LORA_PORT.availableForWrite() >= n) { LORA_PORT.write((const uint8_t*)b, (size_t)n); lora_ok = true; }
  else lora_ok = false;                                      // tampon dolu: paketi at, dongu BEKLEMESIN
}

void printStatus(bool devCsv) {
  if (devCsv) {
    Serial.print(millis()); Serial.print(','); Serial.print(logic.f_ax, 3); Serial.print(',');
    Serial.print(logic.f_ay, 3); Serial.print(','); Serial.print(logic.f_az, 3); Serial.print(',');
    Serial.print(logic.total_g, 3); Serial.print(','); Serial.print(logic.tilt_x, 2); Serial.print(',');
    Serial.print(logic.tilt_y, 2); Serial.print(','); Serial.print(lastRawAlt, 2); Serial.print(',');
    Serial.print(logic.filt_alt, 2); Serial.print(','); Serial.print(logic.rel_alt, 2); Serial.print(',');
    Serial.print(logic.velocity, 2); Serial.print(','); Serial.print(STATE_NAMES[logic.state]); Serial.print(',');
    Serial.print(logic.baro_count); Serial.print(',');
    if (gps.location.isValid()) {
      Serial.print(gps.location.lat(), 6); Serial.print(','); Serial.print(gps.location.lng(), 6);
      Serial.print(','); Serial.println(gps.satellites.value());
    } else Serial.println(F("0.0,0.0,0"));
    return;
  }
  if (simMode) Serial.print(F("[SIM] "));
  Serial.print('['); Serial.print(STATE_NAMES[logic.state]); Serial.print(F("] irt="));
  Serial.print(logic.rel_alt, 1); Serial.print(F("m V=")); Serial.print(logic.velocity, 1);
  Serial.print(F("m/s G=")); Serial.print(logic.total_g, 2);
  Serial.print(F("g baro#=")); Serial.print(logic.baro_count);
  Serial.print(F(" acc#=")); Serial.print(logic.accel_count);
  Serial.print(F(" beta#=")); Serial.println(logic.beta_count);
}

// ------------------------------------------------------------ Seri komutlar -
void resetFlight() {
  pyroDrogue.reset(); pyroMain.reset();
  recoveryClear();
  uint32_t fn = flightNow();
  if (simMode) { simClockMs = 0; simSrc.rewind(); fn = 0; }
  logic.resetToPad(fn);
  if (!logger.ok()) {                                        // LANDED'de dosya kapanmisti: yeni dosya ac
    char hdr[80]; snprintf(hdr, sizeof(hdr), "# FlightComputer %s RESET sim=%d\n", FW_VERSION, (int)simMode);
    sd_ok = logger.begin(hdr);
  }
  Serial.println(F("[SIFIRLANDI]"));
}
void handleSerialCommands() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c != 'r' && c != 'R') continue;
    // NORMAL ucusta yalnizca yerdeyken (PAD / LANDED); USB'ye gelen gurultu ucusu sifirlamasin.
    bool allowed = simMode || mode != MODE_NORMAL || logic.state == STATE_PAD || logic.state == STATE_LANDED;
    if (allowed) resetFlight(); else Serial.println(F("[R] ucus sirasinda reddedildi"));
  }
}

// ---------------------------------------------------------------- Baslatma --
bool initSensors() {
  mpu.setWire(&Wire); mpu.beginAccel(ACC_FULL_SCALE_16_G);
  bool bmp_found = bmp.begin(0x76) || bmp.begin(0x77);
  if (bmp_found)
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL, Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16, Adafruit_BMP280::FILTER_X16, Adafruit_BMP280::STANDBY_MS_1);
  delay(50);
  // Dogrulama: gercekten anlamli veri geliyor mu?
  imu_ok = (mpu.accelUpdate() == 0) && fabsf(IMU_AZ(mpu)) + fabsf(IMU_AX(mpu)) + fabsf(IMU_AY(mpu)) > 0.3f;
  float p = bmp_found ? bmp.readPressure() : NAN;
  baro_ok = bmp_found && p == p && p > 30000.0f && p < 110000.0f;
  return imu_ok && baro_ok;
}

// Sensorler calismadan ucusa IZIN VERME. Surekli yeniden dener.
void haltUntilSensorsOk() {
  while (!initSensors()) {
    ui::message(display, "SENSOR HATASI!", baro_ok ? "Baro: OK" : "Baro: YOK (BMP280)",
                imu_ok ? "IMU : OK" : "IMU : YOK (MPU9250)");
    Serial.println(F("[HATA] Sensor baslatilamadi, 1 sn sonra tekrar denenecek"));
    for (int i = 0; i < 10; i++) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(100); feedGPS(); }
  }
}

void setupSimulation() {
  simSrc.init(SIM_DATA, SIM_ROWS); simClockMs = 0;
  pyroDrogue.setDriveEnabled(SIM_FIRE_PYRO); pyroMain.setDriveEnabled(SIM_FIRE_PYRO);
}

// Menu: kullanici secmezse MENU_TIMEOUT_MS sonra NORMAL UCUS (kartta seri baglanti yoktur).
void selectMode(Thresholds& thr) {
  const char* modlar[] = {"Normal Ucus", "El Testi", "Asansor Testi", "Gelistirme", "SIMULASYON"};
  int sel = ui::menu(display, feedGPS, "MOD SECINIZ:", modlar, 5, 0, MENU_TIMEOUT_MS);
  simMode = (sel == 4);
  mode = (sel == 1) ? MODE_HAND_TEST : (sel == 2) ? MODE_ELEVATOR_TEST : (sel == 3) ? MODE_DEV : MODE_NORMAL;
  thr = makeThresholds(mode);

  if (mode == MODE_HAND_TEST || mode == MODE_ELEVATOR_TEST) {
    thr.beta_enabled = ui::yesNo(display, feedGPS, "Beta (V<0) Aktif?", true);
    thr.launch_accel_g = ui::readFloat(display, feedGPS, "Firlatma G Esigi?", 1.5f, 1.0f, 10.0f, 0.1f);
    thr.apogee_accel_freefall = ui::readFloat(display, feedGPS, "Apogee/Serbest G?", 0.3f, 0.1f, 1.0f, 0.05f);
    if (mode == MODE_ELEVATOR_TEST)
      thr.main_deploy_alt_m = ui::readFloat(display, feedGPS, "Ana Parasut Irt.?", 2.0f, 1.0f, 1000.0f, 1.0f);
    thr.require_rotation = ui::yesNo(display, feedGPS, "Donme Zorunlu?", true);
    if (thr.require_rotation) thr.rot_threshold_deg = ui::readFloat(display, feedGPS, "Donme Esigi (Deg)", 30.0f, 10.0f, 90.0f, 5.0f);
    thr.late_inverted_enabled = ui::yesNo(display, feedGPS, "Gec Acilma(Ters)?", true);
  } else if (mode == MODE_DEV) {
    thr.require_rotation = false;
  }
}

// Ucus ortasinda reset oldu mu? Evet ise menu/kalibrasyon ATLANIR, ucusa devam edilir.
bool tryRecoverFlight() {
  if (!RECOVERY_ENABLED) return false;
  RecoveryRecord rec;
  if (!recoveryLoad(rec)) return false;
  float p = bmp.readPressure();
  float alt = (p == p) ? pressureToAltitude(p) : NAN;
  if (!(alt == alt) || alt - rec.ground_alt < RECOVERY_MIN_ALT_M) { recoveryClear(); return false; }  // yerde: normal acilis

  mode = MODE_NORMAL; simMode = false;
  Thresholds thr = makeThresholds(MODE_NORMAL);
  mpu.accelUpdate();
  uint32_t now = millis();
  logic.begin(thr, rec.ground_alt, alt, IMU_AX(mpu), IMU_AY(mpu), IMU_AZ(mpu), now);
  float cur = alt - rec.ground_alt;
  logic.restore((FlightState)rec.state, cur > rec.max_alt ? cur : rec.max_alt, rec.drogue, rec.mainc, now);
  // Pyro'lar BILEREK yeniden ateslenmez: kayit ateslemeden sonra yazilir; yerdeki insan icin guvenli.
  if (rec.drogue) pyroDrogue.markFired();                    // yalniz bayrak; cikis SURULMEZ
  if (rec.mainc)  pyroMain.markFired();
  sd_ok = logger.begin("# FlightComputer " FW_VERSION " RECOVERED-IN-FLIGHT\n");
  logger.event(now, "RECOVERED_AFTER_RESET");
  Serial.println(F("[KURTARMA] Ucus ortasinda reset algilandi, ucusa devam ediliyor"));
  return true;
}

void calibrateGround(float& ground, float& ax, float& ay, float& az) {
  float sum = 0, sx = 0, sy = 0, sz = 0; int n = 0; uint32_t t0 = millis();
  while (millis() - t0 < CALIBRATION_MS) {
    feedGPS();
    SensorFrame f; readRealSensors(f, millis());
    if (f.altitude_m == f.altitude_m) { sum += f.altitude_m; n++; }
    if (f.ax == f.ax) { sx += f.ax; sy += f.ay; sz += f.az; }
    delay(20);
  }
  if (n < 20) { ground = NAN; return; }                      // baro yeterli veri vermedi
  ground = sum / n; ax = sx / n; ay = sy / n; az = sz / n;
}

void setup() {
  Serial.begin(115200);
  GPS_PORT.begin(GPS_BAUD);
  LORA_PORT.begin(LORA_BAUD);
#if defined(CORE_TEENSY)
  LORA_PORT.addMemoryForWrite(loraTxBuf, sizeof(loraTxBuf)); // blokajsiz gonderim icin ek TX tamponu
#endif
  pinMode(LED_PIN, OUTPUT); digitalWrite(LED_PIN, LOW);
  pyroDrogue.begin(PYRO_DROGUE_PIN); pyroMain.begin(PYRO_MAIN_PIN);   // pyro: hemen LOW
  Wire.begin(); Wire.setClock(400000); delay(100);

  bool oled = display.begin(OLED_I2C_ADDR, true);

  // 1) Sensorler (hata varsa ilerleme)
  bool recovering = false;
  if (!initSensors()) {
    // Reset ucus ortasinda olduysa sensor hatasi yuzunden DURMA: kurtarma dene (baro lazim)
    if (baro_ok) recovering = tryRecoverFlight();
    if (!recovering) { if (oled) haltUntilSensorsOk(); else while (!initSensors()) delay(500); }
  }

  // 2) Ucus ortasinda reset kurtarma
  if (!recovering) recovering = tryRecoverFlight();

  if (!recovering) {
    if (oled) ui::bootScreen(display);
    Thresholds thr = makeThresholds(MODE_NORMAL);
    selectMode(thr);

    float ground = 0, ax = 0, ay = 0, az = 1.0f;
    if (simMode) {
      setupSimulation();
      ui::message(display, "SIMULASYON MODU", "OpenRocket verisi", "pyro cikisi KAPALI");
      delay(1500);
    } else {
      ui::message(display, "KALIBRASYON...", "Roketi oynatma!");
      calibrateGround(ground, ax, ay, az);
      if (!(ground == ground)) {                             // baro kalibrasyon sirasinda veri vermedi
        ui::message(display, "BARO KALIBRASYON", "HATASI!", "Yeniden baslat");
        while (true) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(100); }
      }
    }
    uint32_t now = flightNow();
    logic.begin(thr, ground, ground, ax, ay, az, now);

    char hdr[120]; snprintf(hdr, sizeof(hdr), "# FlightComputer %s mode=%d sim=%d ground_alt=%.2f\n",
                            FW_VERSION, (int)mode, (int)simMode, ground);
    sd_ok = logger.begin(hdr);
    recoveryClear();                                         // eski kayit kalmasin
    if (mode == MODE_NORMAL && !simMode) {
      ui::message(display, "NORMAL MOD AKTIF", sd_ok ? "SD kayit: OK" : "SD YOK! Kayit yok", "[ SISTEM HAZIR ]");
      delay(2500);
    }
  }
  lastSensorMs = millis();
}

// -------------------------------------------------------------------- Loop --
void loop() {
  uint32_t nowReal = millis();
  feedGPS();
  pyroDrogue.update(nowReal); pyroMain.update(nowReal);

  // ---- Olcum + durum makinesi turu
  uint32_t tickInterval = simMode ? (uint32_t)((float)SENSOR_INTERVAL_MS / SIM_SPEED + 0.5f) : SENSOR_INTERVAL_MS;
  if (tickInterval < 1) tickInterval = 1;
  if ((uint32_t)(nowReal - lastSensorMs) >= tickInterval) {
    lastSensorMs = nowReal;
    SensorFrame f;
    uint32_t fnow;
    if (simMode) {
      simClockMs += SENSOR_INTERVAL_MS; fnow = simClockMs;
      float ts = (simClockMs > SIM_PAD_WAIT_MS) ? (float)(simClockMs - SIM_PAD_WAIT_MS) * 0.001f : 0.0f;
      simSrc.sample(ts, logic.ground_alt, f);
      lastRawAlt = f.altitude_m; lastPressure = f.pressure_pa; lastTemp = f.temperature_c;
      imu_ok = baro_ok = true;
    } else {
      fnow = nowReal; readRealSensors(f, nowReal);
    }

    uint8_t ev = logic.update(fnow, f);
    handleEvents(ev, nowReal, fnow);
    updateLED(nowReal);

    // ---- SD kaydi: rampada/inisten sonra seyrek, ucusta her turda
    LogFrame lf = {};
    lf.t_ms = fnow; lf.state = logic.state; lf.flags = (pyroDrogue.fired() ? 1 : 0) | (pyroMain.fired() ? 2 : 0);
    lf.rel_alt = logic.rel_alt; lf.raw_alt = lastRawAlt - logic.ground_alt; lf.vel = logic.velocity;
    lf.total_g = logic.total_g; lf.ax = logic.f_ax; lf.ay = logic.f_ay; lf.az = logic.f_az;
    lf.tilt = logic.tilt_x; lf.pressure = lastPressure; lf.temp = lastTemp;
    lf.baro_cnt = logic.baro_count; lf.accel_cnt = logic.accel_count; lf.beta_cnt = logic.beta_count;
    lf.sats = gps.satellites.isValid() ? gps.satellites.value() : 0;
    if (gps.location.isValid()) { lf.lat = gps.location.lat(); lf.lon = gps.location.lng(); }
    // Rampada seyrek (gecikmeli) kayit, ucusta her turda. Kalkista tampon sirali dokulur.
    logger.push(lf);
    if (logic.state == STATE_PAD || logic.state == STATE_LANDED) {
      if ((uint32_t)(nowReal - lastLogMs) >= (1000u / LOG_PAD_HZ)) { lastLogMs = nowReal; logger.writeOldest(); }
    } else logger.writeLatest();
    logger.service(nowReal); sd_ok = logger.ok();
  }

  // ---- OLED: ucus sirasinda I2C'yi mesgul etme (config.h: OLED_DURING_FLIGHT)
  bool oledAllowed = simMode || mode != MODE_NORMAL || OLED_DURING_FLIGHT ||
                     logic.state == STATE_PAD || logic.state == STATE_LANDED;
  if (oledAllowed && (uint32_t)(nowReal - lastOledMs) >= OLED_INTERVAL_MS) {
    lastOledMs = nowReal;
    feedGPS();
    gps_ok = gps.location.isValid();
    ui::Status s = {mode == MODE_NORMAL ? 'N' : mode == MODE_HAND_TEST ? 'H' : mode == MODE_ELEVATOR_TEST ? 'E' : 'D',
                    &logic, lastPressure, gps_ok, sd_ok, lora_ok, imu_ok, baro_ok,
                    pyroDrogue.fired(), pyroMain.fired(), (int)gps.satellites.value(), simMode};
    ui::drawMain(display, s);
    feedGPS();
  }

  if ((uint32_t)(nowReal - lastPrintMs) >= PRINT_INTERVAL_MS) {
    lastPrintMs = nowReal; printStatus(mode == MODE_DEV && !simMode);
  }
  if ((uint32_t)(nowReal - lastLoraMs) >= LORA_INTERVAL_MS) { lastLoraMs = nowReal; transmitLora(); }

  handleSerialCommands();
}
