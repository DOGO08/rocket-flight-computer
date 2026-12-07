// Mod bazli esik degerleri. Menu / seri komutlar bunlari uzerine yazabilir.
#pragma once
#include "config.h"
#include "flight_logic.h"

static inline fc::Thresholds makeThresholds(fc::FlightMode mode) {
  fc::Thresholds t;                              // varsayilanlar flight_logic.h'de
  if (mode == fc::MODE_HAND_TEST || mode == fc::MODE_ELEVATOR_TEST) {
    // Kucuk hareketlerle (el / asansor) tum durumlar gezilebilsin diye olcekli
    t.launch_accel_g = 1.5f;  t.launch_alt_m = 0.3f;  t.launch_confirm = 2;
    t.burnout_time_ms = 500;  t.coast_min_alt_m = 0.2f;
    t.apogee_drop_m = 0.05f;  t.apogee_baro_count = 3; t.apogee_accel_count = 3;
    t.apogee_accel_freefall = 0.3f;
    t.beta_confirm = 3;       t.beta_min_drop_m = 0.05f;
    t.main_deploy_alt_m = 1.0f; t.main_confirm = 2;
    t.landed_alt_m = 0.5f;    t.landed_band_m = 0.3f;   t.landed_hold_ms = 3000;
    t.launch_baro_alt_m = 0.6f; t.launch_baro_speed_ms = 0.5f;
    t.max_alt_clamp = 500.0f; t.max_alt_jump_m = 20.0f;
    t.backup_apogee_ms = 0;   t.backup_drop_m = 0.0f;   // testte kapali
  } else {
    t.launch_accel_g = ROCKET_LAUNCH_G;  t.launch_alt_m = ROCKET_LAUNCH_ALT_M;
    t.burnout_time_ms = ROCKET_BURNOUT_MS;
    t.coast_min_alt_m = ROCKET_COAST_MIN_ALT_M;
    t.main_deploy_alt_m = ROCKET_MAIN_DEPLOY_M;
    t.backup_apogee_ms = ROCKET_BACKUP_APOGEE_MS;
    t.backup_drop_m = ROCKET_BACKUP_DROP_M;
  }
  return t;
}
