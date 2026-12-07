// Ucus mantigi testleri -- bilgisayarda calisir, donanim gerekmez.
//   make -C test        (veya: g++ -std=c++11 -O1 -I../firmware/FlightComputer host_sim.cpp)
//
// 1) Temiz simulasyon: durum gecisleri ve apogee/ana parasut zamanlari dogru mu?
// 2) Gurultulu Monte Carlo: sahte tetikleme ve kacirma var mi?
// 3) Hata enjeksiyonu: bozuk barometre / olu ivmeolcer / baro cokmesi.
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <random>
#include <string>
#include <vector>
#include "thresholds.h"
#include "sim_data.h"

using namespace fc;

struct Result {
  bool ok = true;
  uint32_t t_launch = 0, t_burnout = 0, t_apogee = 0, t_main = 0, t_landed = 0;
  float apogee_alt = 0; ApogeeReason reason = APO_NONE;
  bool drogue = false, mainc = false; int drogue_n = 0, main_n = 0;
  float true_apogee_alt = 0; float true_apogee_t = 0;
  FlightState final_state = STATE_PAD;
  bool pyro_before_launch = false;
};

enum Fault { F_NONE, F_BARO_SPIKES, F_ACCEL_DEAD, F_BARO_STUCK_AT_APOGEE, F_ACCEL_NAN };

static Result run(unsigned seed, float baro_sigma, float acc_sigma, Fault fault, bool verbose,
                  float tail_s = 20.0f, Thresholds* override_thr = nullptr) {
  std::mt19937 rng(seed); std::normal_distribution<float> N(0.0f, 1.0f);
  Thresholds thr = makeThresholds(MODE_NORMAL);
  if (override_thr) thr = *override_thr;
  const float GROUND = 970.0f;

  SimSource src; src.init(SIM_DATA, SIM_ROWS);
  FlightLogic fl; SensorFrame f;
  src.sample(0, GROUND, f);
  fl.begin(thr, GROUND, GROUND, 0, 0, 1.0f, 0);

  Result r;
  for (int i = 0; i < SIM_ROWS; i++) if (SIM_DATA[i].alt > r.true_apogee_alt) {
    r.true_apogee_alt = SIM_DATA[i].alt; r.true_apogee_t = SIM_DATA[i].t; }

  float t_end = src.endTime() + tail_s;
  float stuck_alt = NAN; FlightState prev = STATE_PAD;
  for (uint32_t now = 0; now < (uint32_t)(t_end * 1000); now += SENSOR_INTERVAL_MS) {
    // Rampada 5 s bekle (simulasyon zamani = now - 5000)
    float ts = (float)((int32_t)now - 5000) * 0.001f; if (ts < 0) ts = 0;
    src.sample(ts, GROUND, f);
    f.altitude_m += baro_sigma * N(rng);
    f.ax += acc_sigma * N(rng); f.ay += acc_sigma * N(rng); f.az += acc_sigma * N(rng);

    if (fault == F_BARO_SPIKES && (rng() % 40) == 0) f.altitude_m += (rng() % 2 ? 1 : -1) * 150.0f;
    if (fault == F_ACCEL_DEAD)  { f.ax = f.ay = 0; f.az = 1.0f; }       // takili ivmeolcer
    if (fault == F_ACCEL_NAN)   { f.ax = f.ay = f.az = NAN; }
    if (fault == F_BARO_STUCK_AT_APOGEE && fl.state >= STATE_COAST) {
      if (std::isnan(stuck_alt)) stuck_alt = f.altitude_m;               // baro donar
      f.altitude_m = stuck_alt;
    }
    // F_ACCEL_DEAD/NAN'da kalkis algilanamaz -> o testlerde baro+ivme AND gerekir.
    uint8_t ev = fl.update(now, f);
    if (ev & EVT_FIRE_DROGUE) { r.drogue = true; r.drogue_n++; if (fl.state < STATE_APOGEE) r.pyro_before_launch = true; }
    if (ev & EVT_FIRE_MAIN)   { r.mainc = true; r.main_n++; }
    if (fl.state != prev) {
      if (verbose) printf("  t=%7.2fs  %-8s -> %-8s  alt=%7.1f m  v=%7.1f m/s  g=%.2f%s\n",
          now * 0.001f, STATE_NAMES[prev], STATE_NAMES[fl.state], fl.rel_alt, fl.velocity, fl.total_g,
          (ev & EVT_FIRE_DROGUE) ? "  [DROGUE]" : (ev & EVT_FIRE_MAIN) ? "  [MAIN]" : "");
      if (fl.state == STATE_BOOST) r.t_launch = now;
      if (fl.state == STATE_COAST) r.t_burnout = now;
      if (fl.state == STATE_APOGEE || fl.state == STATE_LATE_DESCENT) {
        r.t_apogee = now; r.apogee_alt = fl.rel_alt; r.reason = fl.apogee_reason; }
      if (fl.state == STATE_MAIN_DESCENT) r.t_main = now;
      if (fl.state == STATE_LANDED) r.t_landed = now;
      prev = fl.state;
    }
  }
  r.final_state = fl.state;
  return r;
}

static int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); failures++; } \
                              else { printf("  ok  : "); printf(__VA_ARGS__); printf("\n"); } } while (0)

int main() {
  // ------------------------------------------------------------------ 1 ----
  printf("\n[1] Temiz simulasyon (gurultusuz)\n");
  Result r = run(1, 0, 0, F_NONE, true);
  float launch_s = (r.t_launch - 5000) * 0.001f;
  float apo_s = (r.t_apogee - 5000) * 0.001f;
  CHECK(r.final_state == STATE_LANDED, "son durum LANDED (%s)", STATE_NAMES[r.final_state]);
  CHECK(launch_s < 1.0f, "kalkis algilama gecikmesi %.2f s (< 1 s)", launch_s);
  CHECK(r.drogue_n == 1 && r.main_n == 1, "drogue=%d main=%d kez ateslendi (1/1 olmali)", r.drogue_n, r.main_n);
  CHECK(fabsf(apo_s - r.true_apogee_t) < 3.0f, "apogee tespiti gercek apogee'den %.2f s sonra (gercek %.1f s, neden: %s)",
        apo_s - r.true_apogee_t, r.true_apogee_t, APOGEE_REASON_NAMES[r.reason]);
  CHECK(r.apogee_alt > r.true_apogee_alt - 30.0f, "drogue irtifasi %.0f m (gercek tepe %.0f m)", r.apogee_alt, r.true_apogee_alt);
  CHECK(!r.pyro_before_launch, "kalkistan once pyro ateslenmedi");

  // ------------------------------------------------------------------ 2 ----
  printf("\n[2] Monte Carlo: 200 ucus, baro sigma=0.3 m, ivme sigma=0.05 g\n");
  int bad_finish = 0, double_fire = 0, early = 0, late = 0, nonbeta = 0; float worst_late = 0;
  for (unsigned s = 0; s < 200; s++) {
    Result m = run(1000 + s, 0.3f, 0.05f, F_NONE, false, 20.0f);
    if (m.final_state != STATE_LANDED) bad_finish++;
    if (m.drogue_n != 1 || m.main_n != 1) double_fire++;
    float d = (m.t_apogee - 5000) * 0.001f - m.true_apogee_t;
    if (d < -1.0f) early++; if (d > 4.0f) late++; if (d > worst_late) worst_late = d;
    if (m.reason != APO_BETA) nonbeta++;
  }
  CHECK(bad_finish == 0, "tum ucuslar LANDED'e ulasti (%d basarisiz)", bad_finish);
  CHECK(double_fire == 0, "her ucusta tam 1 drogue + 1 main (%d hatali)", double_fire);
  CHECK(early == 0, "apogee'den >1 s ONCE tetikleme yok (%d)", early);
  CHECK(late == 0, "apogee'den >4 s SONRA tetikleme yok (%d, en kotu +%.2f s)", late, worst_late);
  printf("  info: %d/200 ucusta tetikleyici BETA disindaydi\n", nonbeta);

  // ------------------------------------------------------------------ 3 ----
  printf("\n[3] Hata enjeksiyonu\n");
  Result a = run(7, 0.3f, 0.05f, F_BARO_SPIKES, false);
  CHECK(a.drogue_n == 1 && a.main_n == 1 && a.final_state == STATE_LANDED,
        "baro'da rastgele +-150 m sicramalar: normal ucus (drogue=%d main=%d son=%s, reddedilen olcumler filtrelendi)",
        a.drogue_n, a.main_n, STATE_NAMES[a.final_state]);
  float da = (a.t_apogee - 5000) * 0.001f - a.true_apogee_t;
  CHECK(da > -1.0f && da < 4.0f, "  ... apogee gecikmesi %.2f s", da);

  Result b = run(8, 0.3f, 0.05f, F_BARO_STUCK_AT_APOGEE, true, 60.0f);
  CHECK(b.drogue_n == 1 && b.reason == APO_BACKUP_TIME,
        "baro kalkistan sonra DONARSA yedek zamanlayici drogue'u acar (neden=%s, t=%.1f s)",
        APOGEE_REASON_NAMES[b.reason], (b.t_apogee - b.t_launch) * 0.001f);

  Result c = run(9, 0.3f, 0.05f, F_ACCEL_NAN, false);
  CHECK(c.drogue_n == 1 && c.main_n == 1 && c.final_state == STATE_LANDED,
        "ivmeolcer NaN verirse barometre-yalniz kalkis yedegi ucusu yine yonetir (drogue=%d main=%d son=%s)",
        c.drogue_n, c.main_n, STATE_NAMES[c.final_state]);
  Result c2 = run(11, 0.3f, 0.05f, F_ACCEL_DEAD, false);
  CHECK(c2.drogue_n == 1 && c2.main_n == 1 && c2.final_state == STATE_LANDED,
        "ivmeolcer 1 g'de TAKILI kalirsa da ucus yonetilir (drogue=%d main=%d son=%s)",
        c2.drogue_n, c2.main_n, STATE_NAMES[c2.final_state]);

  // Yalnizca baro-yedek (beta + klasik kapali) -> baro dususu yedegi
  Thresholds t = makeThresholds(MODE_NORMAL); t.beta_enabled = false; t.require_rotation = true;
  t.apogee_baro_count = 100000;              // klasik yontem asla tetiklemesin
  Result d2 = run(10, 0.3f, 0.05f, F_NONE, false, 20.0f, &t);
  CHECK(d2.drogue_n == 1 && d2.reason == APO_BACKUP_DROP,
        "beta+klasik devre disiyken irtifa-dusus yedegi tetikler (neden=%s, %.0f m asagida)",
        APOGEE_REASON_NAMES[d2.reason], d2.true_apogee_alt - d2.apogee_alt);

  printf("\n%s (%d hata)\n", failures ? "BASARISIZ" : "TUM TESTLER GECTI", failures);
  return failures ? 1 : 0;
}
