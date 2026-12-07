# Roket Uçuş Kontrol Bilgisayarı (Teensy 4.1)

Roketin hangi aşamada olduğunu sensörlerden anlayan, doğru anda sürükleme (drogue) ve ana paraşütü
ateşleyen, tüm uçuşu SD karta kaydedip LoRa ile yer istasyonuna yayınlayan uçuş yazılımı.

> **Durum:** Uçuş mantığı bilgisayarda OpenRocket simülasyon verisiyle, gürültü ve sensör arızası
> senaryolarıyla test edildi (aşağıya bakın). **Gerçek donanımda henüz test edilmedi.**
> Gerçek uçuştan önce bkz. [Uçuş öncesi kontrol listesi](#uçuş-öncesi-kontrol-listesi).

## Özellikler

- **Durum makinesi:** `PAD → BOOST → COAST → APOGEE → DESCENT → MAIN_D → LANDED` (+ ters dönmüş roket için `LATE_D`)
- **Çok katmanlı apogee tespiti:** beta (hız) yöntemi, barometre + serbest düşüş ivmesi, ve iki bağımsız
  **yedek** (zamanlayıcı, maksimum irtifadan düşüş). Ana algoritma sessizce başarısız olsa bile paraşüt açılır.
- **Sensör arızasına dayanıklı:** ivmeölçer bozulsa/takılsa bile kalkış barometreyle yakalanır; barometre
  sıçramaları (±150 m) filtrelenir; sensör başlatılamazsa uçuşa izin verilmez.
- **Zamanlı pyro:** ateşleme sinyali 2 sn sonra otomatik kesilir, her kanal uçuşta yalnızca bir kez ateşlenir.
- **SD kart kaydı:** 50 Hz, kalkıştan ~1.3 sn **öncesi** dahil (halka tampon), periyodik flush.
- **Uçuş ortası reset kurtarma:** kart uçuşta resetlenirse EEPROM'dan devam eder (zemin irtifası kaybolmaz).
- **Simülasyon modu:** OpenRocket verisiyle (ivme "özgül ivmeye" çevrilerek) tüm uçuşu masada çalıştırır.
- **LoRa telemetri**, OLED arayüz, seri tuşlarla menü (8 sn içinde seçim yapılmazsa otomatik *Normal Uçuş*).

## Donanım

| Bileşen | Bağlantı |
|---|---|
| Teensy 4.1 | ana işlemci, dahili SD yuvası |
| MPU9250 | I²C (`Wire`) – yalnızca ivmeölçer kullanılır, ±16 g |
| BMP280 | I²C `0x76` (olmazsa `0x77`) |
| SH1106 OLED 1.3" | I²C `0x3C` |
| GPS | `Serial6` – GPS TX → pin 25, GPS RX → pin 24 |
| LoRa | `Serial2` – LoRa TX → pin 7, LoRa RX → pin 8 |
| Drogue pyro | pin 28 (MOSFET sürücü) |
| Ana paraşüt pyro | pin 29 (MOSFET sürücü) |
| LED | pin 32 |

Pinler ve tüm ayarlar [`config.h`](firmware/FlightComputer/config.h) içindedir.

## Kurulum

1. Arduino IDE + **Teensyduino**, kart: *Teensy 4.1*.
2. Kütüphaneler (Library Manager): `MPU9250_asukiaaa`, `Adafruit BMP280 Library`, `Adafruit GFX Library`,
   `Adafruit SH110X`, `TinyGPSPlus`. (`SD` ve `EEPROM` Teensyduino ile gelir.)
3. `firmware/FlightComputer/FlightComputer.ino` dosyasını aç, yükle.
4. **`config.h` → "ROKETE ÖZEL" bölümünü kendi roketine göre düzenle** (yanma süresi, ana paraşüt irtifası,
   yedek apogee süresi). Varsayılanlar `sim/alesta_openrocket.csv` simülasyonuna göredir.

## Modlar

Açılışta menü çıkar (seri monitörden `+` / `-` ve Enter). **8 sn içinde tuşa basılmazsa Normal Uçuş başlar.**

| Mod | Amaç |
|---|---|
| Normal Uçuş | gerçek uçuş, eşikler `config.h`'den |
| El Testi | eşikler küçültülür; kartı elinle kaldırıp bırakarak tüm durumları gez |
| Asansör Testi | aynısı, ana paraşüt irtifası menüden ayarlanır |
| Geliştirme | seri porttan CSV akışı |
| Simülasyon | OpenRocket verisini sensör gibi okur, **pyro pinleri sürülmez** (`SIM_FIRE_PYRO=0`) |

Seri komut: `r` → sıfırla (uçuş sırasında reddedilir, yalnızca PAD/LANDED'de çalışır).

## Durum makinesi

```mermaid
stateDiagram-v2
    [*] --> PAD
    PAD --> BOOST: kalkis algilandi
    BOOST --> COAST: yanma suresi doldu
    COAST --> APOGEE: apogee tespiti
    COAST --> LATE_D: apogee tespiti ve roket ters
    APOGEE --> DESCENT: 0.5 sn
    LATE_D --> DESCENT: 0.5 sn
    DESCENT --> MAIN_D: ana parasut irtifasina inildi
    DESCENT --> LANDED: yerde ve irtifa sabit
    MAIN_D --> LANDED: yerde ve irtifa sabit
```

**Kalkış:** ivme > 3 g **ve** irtifa > 20 m (art arda 3 ölçüm). İvmeölçer arızalıysa yedek olarak yalnızca
barometre: irtifa > 40 m **ve** hız > 15 m/s.

**Apogee tetikleyicileri** (hangisinin tetiklediği log ve ekranda yazar):

| Sıra | Yöntem | Koşul |
|---|---|---|
| 1 | `BETA` | hız < −0.5 m/s, art arda 5 ölçüm, maksimum irtifadan ≥ 1 m inmiş |
| 2 | `BARO+ACC` | irtifa son 10 ölçümde 2 m düştü (×5) ve (serbest düşüş ivmesi veya irtifa > 100 m) ve roket döndü |
| 3 | `BKP_DROP` | **yedek:** maksimum irtifadan 40 m aşağıda |
| 4 | `BKP_TIME` | **yedek:** kalkıştan 33 sn geçti |

## Testler

Donanım gerekmez, bilgisayarda çalışır:

```bash
make test
```

| Test | Ne doğrular |
|---|---|
| `test/host_sim.cpp` | Uçuş mantığı: temiz simülasyon; **200 gürültülü uçuş** (Monte Carlo); barometre sıçramaları; ivmeölçer NaN / takılı; barometre donması; yedek tetikleyiciler |
| `test/run_firmware_tests.py` | **Tüm `.ino`** sahte sensör/SD/EEPROM ile çalışır: menü zaman aşımı, kalibrasyon, pyro darbe süresi (2.0 sn), SD kaydı ve sırası, LoRa paket biçimi, simülasyon modu, **uçuş ortası reset kurtarma**, yerde resette kurtarma yok |

Simülasyon sonuçları (ALESTA, tepe 3677 m):

- Apogee, gerçek tepe noktasından **0.7 sn sonra** tespit edilir (drogue tepeden yaklaşık 1.5 m aşağıda açılır).
- 200 gürültülü uçuşta (baro σ = 0.3 m, ivme σ = 0.05 g): erken/geç tetikleme yok, her uçuşta tam 1 drogue + 1 ana paraşüt, hepsi `LANDED`'e ulaştı. En kötü gecikme 0.75 sn.
- Barometre tepede donarsa: yedek zamanlayıcı drogue'u açar.

> Bu testler yazılım mantığını doğrular. Gerçek sensör gürültüsü, titreşim, transonik basınç dalgalanmaları
> ve MOSFET/kablo davranışı için **yer testi ve ısıl/titreşim testi** yine gereklidir.

## Veri formatları

**LoRa** (10 Hz, yer istasyonu uyumlu):
`ms,DURUM,sıcaklık,irtifa,aX,aY,aZ,lat,lon,gpsAlt` (GPS yoksa `NO_FIX,NO_FIX,0.0`)

**SD kayıt** (`FLT000.CSV`, `FLT001.CSV`, …): `t_ms,state,drogue,main,rel_alt_m,raw_alt_m,vel_ms,total_g,ax,ay,az,tilt_deg,pressure_pa,temp_c,baro_cnt,accel_cnt,beta_cnt,lat,lon,sats`
Durum geçişleri `#EVT,…` satırı olarak eklenir. Grafik için:

```bash
pip install matplotlib pandas
python3 tools/plot_log.py FLT000.CSV ucus.png
```

## Kendi simülasyon verin

OpenRocket → *Plot / Export* → CSV (sütun sırası `tools/gen_sim_header.py` başındadır), sonra:

```bash
cp senin.csv sim/alesta_openrocket.csv
make sim-data      # firmware/FlightComputer/sim_data.h yeniden üretilir
```

## Proje yapısı

```
firmware/FlightComputer/
  FlightComputer.ino   donanım katmanı (sensör, SD, LoRa, EEPROM, döngü)
  config.h             TÜM ayarlar
  flight_logic.h       donanımdan bağımsız uçuş mantığı (PC'de test edilir)
  thresholds.h         mod bazlı eşikler
  pyro.h  flight_log.h  ui.h  sim_data.h
sim/        OpenRocket CSV
tools/      sim_data üretici, log grafiği
test/       mantık testi, tüm firmware'i sahte donanımla çalıştıran test
```

## 5.0 → 6.0: neler değişti

| Konu | 5.0 | 6.0 |
|---|---|---|
| Veri kaydı | `sd_ok = true` sabit, hiçbir şey kaydedilmiyordu | gerçek SD kaydı + kalkış öncesi tampon |
| Pyro | pin sonsuza dek HIGH | 2 sn darbe, kanal başına tek atış |
| Beta yöntemi | tek ölçümle tetikliyordu | 5 ölçüm teyidi + maksimumdan düşüş şartı |
| Yedek apogee | yok | zamanlayıcı + irtifa düşüşü |
| Sensör başlatma | kontrol yok | doğrulanır, hata varsa uçuşa izin yok |
| Kalkış | yalnızca ivme | ivme **veya** barometre (ivmeölçer arızasına dayanıklı) |
| Barometre | aralık sınırı | NaN / aralık / ani sıçrama reddi |
| Reset | PAD'e dönüp zemini kaybederdi | EEPROM ile uçuşa devam |
| İniş | yoktu | `LANDED`: LED işareti, kayıt kapanır |
| Simülasyon | sayı satırlarını `String` ile ayrıştırıyordu, koordinat ivmesi veriyordu | zamana göre enterpolasyonlu tablo (`SIM_SPEED` kat hızlı), **özgül ivme** (serbest düşüş testi artık gerçekçi), uçuş saati sanal |
| LoRa | `String`, tampon dolunca döngüyü bloke edebilirdi | `snprintf`, ek TX tamponu, doluysa paketi atar |
| OLED | uçuşta 25 ms I²C yükü | uçuşta kapalı (`OLED_DURING_FLIGHT`) |
| Menü | yorum satırında, hep Normal | 8 sn zaman aşımlı, kartta seri bağlantı yoksa Normal |
| `r` komutu | uçuşta da sıfırlıyordu | yalnızca yerde |
| Kod yapısı | tek 1900 satırlık dosya | modüller, test edilebilir çekirdek |

## Bilinen sınırlamalar

- **Eğim/dönme tespiti ivmeölçerden yapılıyor.** Serbest düşüşte ivmeölçer ≈ 0 g okuduğu için yön bilgisi
  güvenilir değildir; bu yüzden `BETA` ve yedekler dönme şartına bağlı değildir. "Ters kalmış roket"
  (`LATE_D`) kararı yalnızca ivme anlamlıysa (> 0.5 g) verilir. Kalıcı çözüm: jiroskop ile
  tamamlayıcı filtre (yapılacaklar listesinde).
- Barometre transonik geçişte yanıltıcı basınç verebilir; `BETA` yalnızca `COAST`'ta ve ≥ 1 m düşüşle çalışır.
- Kurtarma modu pyro'ları **bilerek yeniden ateşlemez** (ağaçta/elde tutulan roket için güvenlik).
- İvme eksen eşlemesi (`IMU_AX/AY/AZ`) kartın montajına bağlıdır; roket dikken `az ≈ +1 g` olmalı.
- Gerçek donanımda ölçülmemiş: SD yazma gecikmeleri, I²C süreleri, döngü periyodu.

## Yapılacaklar

- [ ] Jiroskopla tamamlayıcı filtre ile gerçek eğim
- [ ] Çift barometre / çift ivmeölçer
- [ ] Ateşleme için ARM anahtarı girişi
- [ ] Yer istasyonu için ayrı depo / ortak paket biçimi

## Uçuş öncesi kontrol listesi

1. `config.h` ROKETE ÖZEL değerleri roket ve motorla uyumlu mu? (yanma süresi, ana paraşüt irtifası, yedek süre)
2. Simülasyon modunda **pyro bağlı değilken** tam uçuş izlendi mi? (`make test` yetmez, kartta da çalıştır)
3. El testi / asansör testi yapıldı mı? LED ve OLED durumları doğru mu?
4. SD kart takılı ve ekranda "SD" çizgisiz mi? Rampada `FLT000.CSV` oluşuyor mu?
5. Roket dikken `aZ ≈ +1 g` mi, ivme ekseni doğru mu?
6. Pyro testi: **ateşleyici/kapsül BAĞLI DEĞİLKEN** LED/ölçüm cihazıyla darbe süresi doğrulandı mı?
7. LoRa paketleri yer istasyonunda doğru ayrışıyor mu?

## Güvenlik

Piroteknik ateşleme tehlikelidir. Kapsüller yalnızca rampada, yetkili kişi gözetiminde bağlanmalı;
test sırasında asla bağlı olmamalıdır. Bu yazılım "olduğu gibi" sunulur, uçuş sorumluluğu kullanıcıya aittir.

## Lisans

MIT, bkz. [LICENSE](LICENSE).
