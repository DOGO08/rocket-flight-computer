// ============================================================================
//  config.h  --  TUM AYARLAR BURADA
//  Ucustan once "ROKETE OZEL" bolumundeki degerleri kendi roketine gore kontrol et.
// ============================================================================
#pragma once

#define FW_VERSION "6.0.0"

// ------------------------------------------------------------ Pinler -------
#define LED_PIN            32
#define PYRO_DROGUE_PIN    28
#define PYRO_MAIN_PIN      29
#define PYRO_ACTIVE_HIGH   1          // MOSFET surucu HIGH ile atesliyorsa 1
#define SCREEN_WIDTH       128
#define SCREEN_HEIGHT      64
#define OLED_I2C_ADDR      0x3C

// Seri portlar (Teensy 4.1)
// GPS_TX -> Teensy RX6 (pin 25) | GPS_RX -> Teensy TX6 (pin 24)
#define GPS_PORT           Serial6
#define GPS_BAUD           9600
// LORA_TX -> Teensy RX2 (pin 7) | LORA_RX -> Teensy TX2 (pin 8)
#define LORA_PORT          Serial2
#define LORA_BAUD          9600

// MPU9250 eksen esleme: sensor eksenlerinin roket eksenlerine karsiligi.
// Orijinal kodla ayni: ax = accelX, az(burun) = accelY, ay = accelZ
// (roket dikken az = +1 g okumali. Okumuyorsa burayi duzelt.)
#define IMU_AX(mpu)        ((mpu).accelX())
#define IMU_AY(mpu)        ((mpu).accelZ())
#define IMU_AZ(mpu)        ((mpu).accelY())
#define BMP_SEA_LEVEL_HPA  1013.25f

// ------------------------------------------------------- Zamanlama ---------
#define SENSOR_INTERVAL_MS 20         // 50 Hz olcum + durum makinesi
#define OLED_INTERVAL_MS   200
#define PRINT_INTERVAL_MS  100
#define LORA_INTERVAL_MS   100        // 9600 baud'da paket ~70 ms: daha sik gonderme!
#define CALIBRATION_MS     2000       // pad irtifasi ortalamasi

// ------------------------------------------------- ROKETE OZEL (kontrol et) -
#define ROCKET_BURNOUT_MS      6750   // motorun gercek yanma suresi (sim: 6.75 s)
#define ROCKET_LAUNCH_G        3.0f
#define ROCKET_LAUNCH_ALT_M    20.0f
#define ROCKET_COAST_MIN_ALT_M 100.0f
#define ROCKET_MAIN_DEPLOY_M   600.0f

// Yedek apogee (ana algoritma sessizce basarisiz olursa devreye girer).
// BACKUP_APOGEE: kalkistan beri bu sure gecince drogue'u zorla ac.
//   -> Beklenen apogee zamaninin ~%20 uzeri onerilir (sim: 27.6 s -> 33 s).
// BACKUP_DROP: maksimum irtifadan bu kadar dusunce drogue'u zorla ac.
#define ROCKET_BACKUP_APOGEE_MS 33000
#define ROCKET_BACKUP_DROP_M    40.0f

// ------------------------------------------------------------ Pyro ---------
#define PYRO_PULSE_MS      2000       // atesleme sinyali suresi, sonra LOW'a doner

// ------------------------------------------------------ Veri kaydi (SD) -----
#define LOG_ENABLED            1
#define LOG_PAD_HZ             5      // rampada seyrek kayit (kart sismesin)
#define LOG_FLUSH_MS           1000   // kartta bu aralikla flush (veri guvenligi)
#define LOG_RING_FRAMES        64     // kalkistan ONCEKI ~1.3 s'yi de kaydet

// --------------------------------------------------------- Arayuz -----------
#define MENU_TIMEOUT_MS        8000   // menu bu surede secilmezse NORMAL UCUS
#define OLED_DURING_FLIGHT     0      // 0: BOOST..DESCENT arasi ekrani guncelleme (I2C yuku)
                                      //    (el/asansor testinde her zaman acik)

// ------------------------------------------------ Ucus ici reset kurtarma ---
#define RECOVERY_ENABLED       1      // EEPROM'a durum yaz, reset sonrasi devam et
#define RECOVERY_MIN_ALT_M     30.0f  // acilista bu irtifanin ustundeyse "havada" say

// ------------------------------------------------------- Simulasyon ---------
#define SIM_SPEED              10.0f  // 1 = gercek zaman, 10 = 10 kat hizli
#define SIM_FIRE_PYRO          0      // 1: simulasyonda pyro cikislarini GERCEKTEN surer
                                      //    (UYARI: kapsulleri/atesleyicileri BAGLAMA!)
