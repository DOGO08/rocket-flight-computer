// ============================================================================
//  flight_logic.h  --  Donanimdan bagimsiz ucus mantigi
//
//  Bu dosyada Arduino/Teensy'e ait HICBIR sey yok. Bu sayede ayni kod hem
//  Teensy'de hem de bilgisayarda (test/host_sim.cpp) derlenip test edilebilir.
//
//  Icerik: filtreler, irtifa/hiz kestirimi, ucus durum makinesi, apogee tespiti
//  (barometre + ivme + beta + yedekler), inis tespiti, simulasyon kaynagi.
//  Zaman her zaman disaridan (now_ms) verilir; bu dosya millis() cagirmaz.
// ============================================================================
#pragma once
#include <stdint.h>
#include <math.h>

#ifndef FC_PROGMEM
#define FC_PROGMEM
#endif

namespace fc {

// ---------------------------------------------------------------- Tipler ----
enum FlightMode : uint8_t { MODE_NORMAL, MODE_HAND_TEST, MODE_ELEVATOR_TEST, MODE_DEV };

enum FlightState : uint8_t {
  STATE_PAD, STATE_BOOST, STATE_COAST, STATE_APOGEE,
  STATE_DESCENT, STATE_MAIN_DESCENT, STATE_LATE_DESCENT, STATE_LANDED,
  STATE_COUNT
};
static const char* const STATE_NAMES[STATE_COUNT] =
  {"PAD", "BOOST", "COAST", "APOGEE", "DESCENT", "MAIN_D", "LATE_D", "LANDED"};

// Apogee'nin NEDEN tetiklendigi (log ve ekran icin)
enum ApogeeReason : uint8_t {
  APO_NONE, APO_BETA, APO_BARO_ACCEL, APO_BACKUP_DROP, APO_BACKUP_TIME
};
static const char* const APOGEE_REASON_NAMES[] =
  {"-", "BETA", "BARO+ACC", "BKP_DROP", "BKP_TIME"};

// update() donus degeri (bit maskesi)
enum : uint8_t {
  EVT_NONE = 0, EVT_STATE_CHANGED = 1, EVT_FIRE_DROGUE = 2, EVT_FIRE_MAIN = 4
};

struct Thresholds {
  // --- Kalkis (PAD -> BOOST)
  float    launch_accel_g   = 3.0f;
  float    launch_alt_m     = 20.0f;
  int      launch_confirm   = 3;        // art arda kac olcum (3 x 20 ms)
  // Ivmeolcer bozuksa kalkisi YALNIZCA barometreyle de yakala (yedek):
  float    launch_baro_alt_m   = 40.0f;
  float    launch_baro_speed_ms = 15.0f;
  // --- Motor yanma suresi (BOOST -> COAST)
  uint32_t burnout_time_ms  = 4400;
  // --- Apogee: klasik yontem (barometre dususu + serbest dusus ivmesi)
  float    coast_min_alt_m  = 100.0f;
  float    apogee_drop_m    = 2.0f;     // son 10 olcumde bu kadar dusus
  int      apogee_baro_count = 5;
  float    apogee_accel_freefall = 0.15f;
  int      apogee_accel_count = 5;
  // --- Apogee: beta yontemi (hiz < esik), artik DEBOUNCE'lu
  bool     beta_enabled     = true;
  float    beta_velocity_ms = -0.5f;
  int      beta_confirm     = 5;        // art arda kac olcum
  float    beta_min_drop_m  = 1.0f;     // max irtifadan en az bu kadar inmis olmali
  // --- Apogee: yedekler (0 = kapali)
  uint32_t backup_apogee_ms = 0;        // kalkistan itibaren zorla ac
  float    backup_drop_m    = 0.0f;     // max irtifadan bu kadar dusunce zorla ac
  // --- Donme / ters donme (ivmeolcer tabanli)
  bool     require_rotation = true;
  float    rot_threshold_deg = 30.0f;
  bool     late_inverted_enabled = true;
  // --- Ana parasut
  float    main_deploy_alt_m = 600.0f;
  int      main_confirm     = 3;
  // --- Inis tespiti
  float    landed_alt_m     = 15.0f;
  float    landed_band_m    = 2.0f;     // bu sure boyunca irtifa +-bu bantta kalirsa indi
  uint32_t landed_hold_ms   = 5000;
  // --- Barometre savunmasi
  float    max_alt_clamp    = 12000.0f;
  float    max_alt_jump_m   = 50.0f;    // tek olcumde bundan buyuk ziplama = hatali
};

// ------------------------------------------------------------- Filtreler ----
struct KalmanState { float x, p, q, r; };

static inline float kalmanUpdate(KalmanState& s, float meas) {
  s.p += s.q;
  float k = s.p / (s.p + s.r);
  s.x = s.x + k * (meas - s.x);
  s.p = (1.0f - k) * s.p;
  return s.x;
}
static inline void kalmanPrime(KalmanState& s, float v) { s.x = v; s.p = 1.0f; }

struct MedianFilter {
  static const int WIDTH = 5;
  float buf[WIDTH]; int idx;
  void init(float v) { idx = 0; for (int i = 0; i < WIDTH; i++) buf[i] = v; }
  float update(float v) {
    buf[idx] = v; idx = (idx + 1) % WIDTH;
    float s[WIDTH];
    for (int i = 0; i < WIDTH; i++) s[i] = buf[i];
    for (int i = 0; i < WIDTH - 1; i++)
      for (int j = 0; j < WIDTH - i - 1; j++)
        if (s[j] > s[j + 1]) { float t = s[j]; s[j] = s[j + 1]; s[j + 1] = t; }
    return s[WIDTH / 2];
  }
};

// Son N irtifa olcumunu tutar; "en eski - en yeni" farki pozitifse irtifa dusuyor.
struct AltitudeDropTracker {
  static const int MAX_HISTORY = 10;
  float buf[MAX_HISTORY]; int head; int count;
  void init() { head = 0; count = 0; for (int i = 0; i < MAX_HISTORY; i++) buf[i] = 0.0f; }
  void push(float alt) { buf[head] = alt; head = (head + 1) % MAX_HISTORY; if (count < MAX_HISTORY) count++; }
  // Tampon dolmadan 0 doner (yarim dolu tampon sahte dusus uretmesin).
  float drop() const {
    if (count < MAX_HISTORY) return 0.0f;
    return buf[head] - buf[(head - 1 + MAX_HISTORY) % MAX_HISTORY];  // head = en eski
  }
};

// --------------------------------------------------------- Sensor girdisi ----
struct SensorFrame {
  float ax, ay, az;          // g cinsinden, roket eksenine gore (az = burun yonu)
  float altitude_m;          // barometrik mutlak irtifa
  float pressure_pa;
  float temperature_c;
  float tilt_override_deg;   // NAN degilse egim bu degerdir (simulasyon icin)
};

static inline bool finiteOk(float v) { return v == v && v > -1e9f && v < 1e9f; }

// ---------------------------------------------------------- Ucus mantigi ----
class FlightLogic {
 public:
  Thresholds thr;

  // --- Cikti / durum (ekran, log ve telemetri bunlari okur)
  FlightState state = STATE_PAD;
  ApogeeReason apogee_reason = APO_NONE;
  float f_ax = 0, f_ay = 0, f_az = 0;        // filtrelenmis ivme [g]
  float total_g = 0, signed_g = 0;
  float tilt_x = 0, tilt_y = 0;              // derece
  float filt_alt = 0, ground_alt = 0, rel_alt = 0, max_alt = 0;
  float velocity = 0;
  int  baro_count = 0, accel_count = 0, beta_count = 0;
  bool beta_latched = false, apogee_detected = false;
  bool rotating = false, inverted = false;
  bool drogue_fired = false, main_fired = false;
  uint32_t launch_ms = 0, apogee_ms = 0, state_entered_ms = 0;
  int rejected_baro = 0;                     // toplam reddedilen barometre olcumu

  void begin(const Thresholds& t, float ground_altitude, float start_altitude,
             float ax, float ay, float az, uint32_t now_ms) {
    thr = t;
    kf_ax = {ax, 1.0f, 0.3f, 1.0f};  kf_ay = {ay, 1.0f, 0.3f, 1.0f};
    kf_az = {az, 1.0f, 0.3f, 1.0f};
    kf_alt = {start_altitude, 1.0f, 0.1f, 2.0f};
    kf_angx = {0, 1.0f, 0.5f, 1.5f}; kf_angy = {0, 1.0f, 0.5f, 1.5f};
    kf_vel = {0, 1.0f, 0.2f, 1.5f};
    med.init(start_altitude); tracker.init();
    ground_alt = ground_altitude; filt_alt = start_altitude; last_good_alt = start_altitude;
    rel_alt = start_altitude - ground_altitude; max_alt = rel_alt > 0 ? rel_alt : 0;
    prev_rel_for_vel = rel_alt; last_vel_ms = now_ms; velocity = 0;
    f_ax = ax; f_ay = ay; f_az = az;
    total_g = sqrtf(ax * ax + ay * ay + az * az); signed_g = az;
    clearFlightFlags();
    enter(STATE_PAD, now_ms, false);
  }

  // Ucus ortasinda reset olduktan sonra kaldigi yerden devam (EEPROM'dan).
  void restore(FlightState s, float max_altitude, bool drogue, bool mainc, uint32_t now_ms) {
    max_alt = max_altitude; drogue_fired = drogue; main_fired = mainc;
    apogee_detected = (s >= STATE_APOGEE);
    if (s == STATE_BOOST) s = STATE_COAST;             // yanma suresi bilinmiyor
    launch_ms = now_ms - thr.burnout_time_ms;          // yedek zamanlayici kismen tuketilmis say
    enter(s, now_ms, false);
  }

  // Tek bir olcum turu. Donus: EVT_* bit maskesi.
  uint8_t update(uint32_t now, const SensorFrame& f) {
    estimate(now, f);
    return stepStateMachine(now);
  }

  // Pad'e don (el / asansor testi ve 'r' komutu icin)
  void resetToPad(uint32_t now) {
    clearFlightFlags();
    max_alt = rel_alt > 0 ? rel_alt : 0;
    enter(STATE_PAD, now, false);
  }

 private:
  KalmanState kf_ax, kf_ay, kf_az, kf_alt, kf_angx, kf_angy, kf_vel;
  MedianFilter med; AltitudeDropTracker tracker;
  float last_good_alt = 0, prev_rel_for_vel = 0; uint32_t last_vel_ms = 0;
  int rot_cnt = 0, inv_cnt = 0, launch_cnt = 0, main_cnt = 0;
  uint32_t landed_since_ms = 0; bool landed_timer = false; float landed_ref_alt = 0;
  int reject_streak = 0;
  uint8_t pending = EVT_NONE;

  void clearFlightFlags() {
    apogee_reason = APO_NONE; baro_count = accel_count = beta_count = 0;
    beta_latched = apogee_detected = false; rotating = inverted = false;
    drogue_fired = main_fired = false; rot_cnt = inv_cnt = launch_cnt = main_cnt = 0;
    landed_timer = false; launch_ms = apogee_ms = 0; reject_streak = 0;
  }

  void enter(FlightState s, uint32_t now, bool report) {
    state = s; state_entered_ms = now;
    if (report) pending |= EVT_STATE_CHANGED;
  }

  void estimate(uint32_t now, const SensorFrame& f) {
    // --- Ivme
    float ax = finiteOk(f.ax) ? f.ax : f_ax;
    float ay = finiteOk(f.ay) ? f.ay : f_ay;
    float az = finiteOk(f.az) ? f.az : f_az;
    f_ax = kalmanUpdate(kf_ax, ax); f_ay = kalmanUpdate(kf_ay, ay); f_az = kalmanUpdate(kf_az, az);
    total_g = sqrtf(f_ax * f_ax + f_ay * f_ay + f_az * f_az);
    signed_g = f_az;

    // --- Egim (ivmeolcer tabanli; serbest dususte guvenilir DEGIL, bkz. README)
    float rx, ry;
    if (finiteOk(f.tilt_override_deg)) { rx = f.tilt_override_deg; ry = 0; }
    else {
      rx = atan2f(f_ay, sqrtf(f_ax * f_ax + f_az * f_az)) * 57.29578f;
      ry = atan2f(-f_ax, sqrtf(f_ay * f_ay + f_az * f_az)) * 57.29578f;
    }
    tilt_x = kalmanUpdate(kf_angx, rx); tilt_y = kalmanUpdate(kf_angy, ry);
    float mag = sqrtf(tilt_x * tilt_x + tilt_y * tilt_y);
    rot_cnt = (mag > thr.rot_threshold_deg) ? rot_cnt + 1 : 0;
    rotating = (rot_cnt >= 3);
    float z_norm = (total_g > 0.5f) ? (f_az / total_g) : 0.0f;   // anlamli okuma yoksa karar verme
    inv_cnt = (z_norm < -0.8f) ? inv_cnt + 1 : 0;
    inverted = (inv_cnt >= 3);

    // --- Irtifa: reddet (NaN / aralik disi / ani ziplama) -> medyan -> Kalman
    float a = f.altitude_m; bool bad = !finiteOk(a);
    if (!bad && (a > ground_alt + thr.max_alt_clamp || a < ground_alt - 50.0f)) bad = true;
    if (!bad && fabsf(a - last_good_alt) > thr.max_alt_jump_m) bad = true;
    if (bad && ++reject_streak > 10) { bad = false; }      // 10 ust uste red: gercek degisim say
    if (bad) { a = last_good_alt; rejected_baro++; } else { reject_streak = 0; last_good_alt = a; }
    filt_alt = kalmanUpdate(kf_alt, med.update(a));
    rel_alt = filt_alt - ground_alt;
    if (rel_alt > max_alt) max_alt = rel_alt;
    tracker.push(filt_alt);

    // --- Hiz (irtifa turevi, >= 50 ms aralikla)
    float dt = (float)(now - last_vel_ms) * 0.001f;
    if (dt >= 0.05f) {
      velocity = kalmanUpdate(kf_vel, (rel_alt - prev_rel_for_vel) / dt);
      prev_rel_for_vel = rel_alt; last_vel_ms = now;
    }
  }

  // Apogee tespiti (yalnizca COAST'ta cagrilir). true -> tetiklendi.
  bool detectApogee(uint32_t now) {
    baro_count  = (tracker.drop() > thr.apogee_drop_m) ? baro_count + 1 : 0;
    accel_count = (total_g < thr.apogee_accel_freefall) ? accel_count + 1 : 0;

    bool beta_cond = thr.beta_enabled && rel_alt > thr.coast_min_alt_m &&
                     velocity < thr.beta_velocity_ms && (max_alt - rel_alt) > thr.beta_min_drop_m;
    beta_count = beta_cond ? beta_count + 1 : 0;
    if (beta_count >= thr.beta_confirm) beta_latched = true;

    bool classic = ((baro_count >= thr.apogee_baro_count && accel_count >= thr.apogee_accel_count) ||
                    (baro_count >= thr.apogee_baro_count && rel_alt > thr.coast_min_alt_m)) &&
                   (thr.require_rotation ? rotating : true);

    if (beta_latched)  { apogee_reason = APO_BETA; return true; }
    if (classic)       { apogee_reason = APO_BARO_ACCEL; return true; }
    if (thr.backup_drop_m > 0 && max_alt > thr.coast_min_alt_m &&
        (max_alt - rel_alt) > thr.backup_drop_m)
                       { apogee_reason = APO_BACKUP_DROP; return true; }
    if (thr.backup_apogee_ms > 0 && (now - launch_ms) >= thr.backup_apogee_ms)
                       { apogee_reason = APO_BACKUP_TIME; return true; }
    return false;
  }

  uint8_t stepStateMachine(uint32_t now) {
    pending = EVT_NONE;
    switch (state) {
      case STATE_PAD:
        {
          bool by_accel = total_g > thr.launch_accel_g && rel_alt > thr.launch_alt_m;
          bool by_baro  = rel_alt > thr.launch_baro_alt_m && velocity > thr.launch_baro_speed_ms;
          launch_cnt = (by_accel || by_baro) ? launch_cnt + 1 : 0;
        }
        if (launch_cnt >= thr.launch_confirm) {
          launch_ms = now; baro_count = accel_count = beta_count = 0;
          enter(STATE_BOOST, now, true);
        }
        break;

      case STATE_BOOST:
        if (now - launch_ms >= thr.burnout_time_ms) {
          baro_count = accel_count = beta_count = 0;
          enter(STATE_COAST, now, true);
        }
        break;

      case STATE_COAST:
        if (detectApogee(now)) {
          apogee_detected = true; apogee_ms = now;
          if (thr.late_inverted_enabled && inverted) {
            drogue_fired = main_fired = true;
            pending |= EVT_FIRE_DROGUE | EVT_FIRE_MAIN;
            enter(STATE_LATE_DESCENT, now, true);
          } else {
            drogue_fired = true; pending |= EVT_FIRE_DROGUE;
            enter(STATE_APOGEE, now, true);
          }
        }
        break;

      case STATE_APOGEE:
      case STATE_LATE_DESCENT:
        if (now - state_entered_ms > 500) enter(STATE_DESCENT, now, true);
        break;

      case STATE_DESCENT:
        main_cnt = (rel_alt <= thr.main_deploy_alt_m) ? main_cnt + 1 : 0;
        if (!main_fired && main_cnt >= thr.main_confirm) {
          main_fired = true; pending |= EVT_FIRE_MAIN;
          enter(STATE_MAIN_DESCENT, now, true);
        } else checkLanded(now);
        break;

      case STATE_MAIN_DESCENT:
        checkLanded(now);
        break;

      case STATE_LANDED:
      default:
        break;
    }
    return pending;
  }

  // Inis: yerde (rel_alt < landed_alt_m) VE irtifa landed_hold_ms boyunca
  // +-landed_band_m bandindan cikmadi. (Hiz turevi yerine bant: gurultuye dayanikli.)
  void checkLanded(uint32_t now) {
    if (rel_alt >= thr.landed_alt_m) { landed_timer = false; return; }
    if (!landed_timer || fabsf(rel_alt - landed_ref_alt) > thr.landed_band_m) {
      landed_timer = true; landed_since_ms = now; landed_ref_alt = rel_alt; return;
    }
    if (now - landed_since_ms >= thr.landed_hold_ms) enter(STATE_LANDED, now, true);
  }
};

// ---------------------------------------------------- Simulasyon kaynagi ----
// OpenRocket CSV'sinden uretilen satir (tools/gen_sim_header.py)
struct SimRow { float t, alt, vz, vt, az, p_mbar; };

class SimSource {
 public:
  void init(const SimRow* rows, int n) { rows_ = rows; n_ = n; idx_ = 0; }
  void rewind() { idx_ = 0; }
  float endTime() const { return rows_[n_ - 1].t; }

  // t_s: simulasyon zamani [s]. Veri bittikten sonra son satir tutulur.
  // OpenRocket "koordinat ivmesi" verir; ivmeolcer ise "ozgul ivme" (proper) olcer:
  //   a_ozgul = a_koordinat + g   (rampada 1 g, serbest dususte 0 g)
  void sample(float t_s, float ground_alt, SensorFrame& out) {
    while (idx_ < n_ - 2 && rows_[idx_ + 1].t <= t_s) idx_++;
    const SimRow& a = rows_[idx_]; const SimRow& b = rows_[idx_ + 1];
    float span = b.t - a.t;
    float u = (span > 1e-6f) ? (t_s - a.t) / span : 0.0f;
    if (u < 0) u = 0; if (u > 1) u = 1;
    float alt = a.alt + (b.alt - a.alt) * u;
    float vz  = a.vz  + (b.vz  - a.vz)  * u;
    float vt  = a.vt  + (b.vt  - a.vt)  * u;
    float acc = a.az  + (b.az  - a.az)  * u;
    float p   = a.p_mbar + (b.p_mbar - a.p_mbar) * u;
    out.ax = 0; out.ay = 0; out.az = (acc + 9.81f) / 9.81f;
    out.altitude_m = ground_alt + alt;
    out.pressure_pa = p * 100.0f;
    out.temperature_c = 25.0f;
    // Egim = ucus yolu acisi (dikeyden). Apogee'de roket yatar -> ~90 derece.
    float c = (vt > 2.0f) ? vz / vt : 1.0f;
    if (c > 1) c = 1; if (c < -1) c = -1;
    out.tilt_override_deg = acosf(c) * 57.29578f;
  }
 private:
  const SimRow* rows_ = nullptr; int n_ = 0; int idx_ = 0;
};

}  // namespace fc
