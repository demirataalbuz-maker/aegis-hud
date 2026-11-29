# AegisHUD — Duvar Arkası Canlı & Elektronik Algılama (Tek Göz HUD)

**AegisHUD**, arama-kurtarma (enkaz/duman) ve taktik saha senaryoları için tasarlanmış, **Wi-Fi kullanmayan**, **kablolu anti-jam mimariye** sahip, **tek göz şeffaf HUD (vizör)** tabanlı hibrit algılama projesidir.

Tek bir sistemde iki algılama katmanını birleştirir:
1. **Engel / Duvar Arkası Canlı İnsan Takibi** *(24 GHz mmWave FMCW radar — v2'de 1–3 GHz kalın duvar/enkaz SDR mikro-Doppler)*
2. **Gizli / Aktif Elektronik Cihaz Tespiti** *(Pasif RF spektrum taraması `RTL-SDR` — v2'de kapalı devreler için `NLJD 2f0/3f0` harmonik analizi)*

> **Sıfır Kurulumla Hemen Dene:** Hiçbir harici Python paketi kurmadan canlı **Web HUD + PC Kamera AR + Kuşbakışı Radar + RF Spektrum Simülatörünü** saniyeler içinde kendi bilgisayarında çalıştırabilirsin.

---

## Sistem Mimarisi

Sensörler, işlem birimi ve tek göz HUD arasındaki tüm bağlantılar **kabloludur**; Wi-Fi veya Bluetooth kullanılmaz.

```mermaid
flowchart LR
    subgraph SENSORS["Sensör Katmanı (Wi-Fi Yok)"]
        R1["Duvar Arkası Radar (HLK-LD2450 24GHz / v2: 1-3GHz SDR)"]
        R2["Elektronik Sensörü (RTL-SDR Pasif RF / v2: NLJD 2f0-3f0)"]
        IMU["9-Eksen IMU (BNO085 / BNO055 — Kafa Yönelimi)"]
    end

    subgraph CORE["İşleme Birimi (PC / Raspberry Pi 5 — Python)"]
        TRK["2B Kalman Takibi & Multipath Hayalet Eleme"]
        FUS["Sensör Füzyonu & IMU Hedef Kilidi"]
        HUD["HUD Çizici (Tam Siyah Şeffaf Arka Plan)"]
    end

    subgraph DISPLAY["Tek Göz HUD (Kablolu Anti-Jam)"]
        OPT["2.8 inç HDMI IPS / Micro OLED + 45° Yarı Saydam Prizma"]
    end

    R1 --> TRK
    IMU --> TRK
    IMU --> FUS
    R2 --> FUS
    TRK --> FUS
    FUS --> HUD
    HUD --> OPT
```

---

## Fiziksel Gerçekçilik & Aşamalı Kapsam (v1 vs. v2)

Bu proje bilim kurgu ("X-ray görüşü") değil, gerçek RF fiziğine göre iki aşamalı planlanmıştır:

| Yetenek | **v1 (MVP — Çalışan Prototip)** | **v2 (İleri Ar-Ge — Kalın Duvar & Kapalı Devre)** |
| :--- | :--- | :--- |
| **İnsan Algılama** | `HLK-LD2450` (24 GHz) — Karanlık, duman, plastik, ahşap kapı ve tek kat alçıpan arkasında **1–3 kişi X-Y konum + hız** | `PlutoSDR` + 2× Vivaldi anten (1–3 GHz) — Kalın tuğla/beton ve enkazda **mesafe + 0.1–0.5 Hz mikro-Doppler nefes/kalp atışı** |
| **Elektronik Tespiti** | `RTL-SDR Blog V3` (pasif) — Taban gürültüsü üstünde **+10 dB** aktif RF/elektronik sızıntı alarmı | **NLJD** — Kapalı/pilsiz devrelerde yarı iletken **2. harmonik ($2f_0$)** vs. paslı metal **3. harmonik ($3f_0$)** ayrımı |
| **Jammer Dayanımı** | 24 GHz radar + pasif SDR + kablolu HUD *(standart 2.4/5.8 GHz jammer'lardan etkilenmez)* | Geniş bant UWB/FMCW + tamamen kablolu sensör-ekran hattı |
| **Görüntüleme** | PC + Webcam AR veya Raspberry Pi 5 + `2.8"` HDMI IPS / Micro OLED + beam splitter | Yüksek parlaklıklı monoküler optik waveguide / AR gözlük |

### v1 (`HLK-LD2450` — 24 GHz) Gerçek Engel Performansı

| Engel Tipi | Tahmini Verim | Gerçek Menzil | Açıklama |
| :--- | :---: | :---: | :--- |
| Karanlık / Duman / Plastik / Cam / Perde | **%85 – 95** | 5 – 6 m | Engel yokmuş gibi canlı X-Y takip |
| Ahşap oda kapısı / Sunta / Tek kat alçıpan | **%65 – 80** | 3 – 4.5 m | Yürüyen/hareketli insanı net takip eder |
| Metal profilli kalın alçıpan / İnce tuğla | **%20 – 40** | 1 – 2 m | Sinyal zayıflar, yansımalar artar |
| Kalın beton duvar / Deprem enkazı / Çelik kapı | **%0** | 0 m | 24 GHz kalın betonu delmez *(v2 1–3 GHz SDR gerektirir)* |

---

## Hemen Çalıştır (Sıfır Kurulum!)

Python 3 dışında **hiçbir ek paket gerekmez**. Projeyi klonlayıp tek komutla canlı simülatörü açabilirsin:

```bash
git clone https://github.com/demirataalbuz-maker/aegis-hud.git
cd aegis-hud

# 1. Canlı Web HUD + PC Kamera AR + Kuşbakışı Radar + RF Spektrum Simülatörü
python3 main.py

# 2. Doğrudan tam siyah (yarı saydam prizma / AR gözlük uyumlu) Tek Göz HUD modu
python3 main.py --view hud

# 3. Pencere açmadan 90 karelik uçtan uca doğrulama
python3 main.py --headless-test

# 4. Birim & entegrasyon testlerini çalıştır (8 test)
python3 -m unittest discover -s tests -v
```

### Canlı Arayüz Kontrolleri

| Tuş / Buton | İşlev |
| :--- | :--- |
| `V` | **PC Kamerası Aç/Kapat** — Canlı kameranın üstüne şeffaf HUD bindirir |
| `A` / `D` (`←` / `→`) | Kafayı sola / sağa çevir *(IMU kilit geçişi ve dünya-çerçevesi takibi)* |
| `W` / `S` (`↑` / `↓`) | Kafayı yukarı / aşağı eğ |
| `R` | Kafa yönünü ortaya (`0°`) sıfırla |
| `M` | **Çift Panel Debug** ↔ **Tam Siyah Tek Göz HUD** arasında geçiş |
| `E` | Duvar arkasındaki aktif gizli elektronik cihazı aç / kapat |
| `N` | **NLJD** kapalı devre modunu döngüle (*Yarı İletken `2f0`* → *Paslı Metal `3f0`* → *Kapalı*) |
| `J` | **2.4 GHz Jammer** simülasyonunu aç / kapat *(24 GHz radar ve kablolu HUD etkilenmez)* |
| `G` | Tek karelik multipath hayalet yansıma ekle *(Kalman filtresinin elemesini izle)* |
| `C` | RF taban gürültüsünü yeniden kalibre et |

---

## Proje Klasör Yapısı

```text
aegis_hud/
├── config.yaml                 # Görüş açısı (FOV), radar/IMU/RF eşik değerleri
├── main.py                     # Ana başlatıcı (mock/hardware, web/tk/webcam, headless-test)
├── requirements.txt            # İsteğe bağlı gerçek donanım bağımlılıkları
├── sensors/
│   ├── base.py                 # Ortak veri yapıları (RadarMeasurement, RFAlert, IMUState...)
│   ├── radar_ld2450.py         # Gerçek HLK-LD2450 30-bayt ikili UART çözücü + simülatör
│   ├── rf_rtlsdr.py            # Gerçek RTL-SDR FFT taban kalibrasyonu + NLJD/Jammer simülatörü
│   └── imu_bno085.py           # Gerçek BNO085 I2C sürücüsü + klavye IMU simülatörü
├── core/
│   ├── calibration.py          # Kafa <-> Dünya dönüşümü ve pinhole HUD izdüşümü
│   ├── tracker.py              # Sıfır bağımlılıklı 2B Kalman filtresi + hayalet eleme
│   ├── fusion.py               # IMU sabitleme kilidi + radar & RF füzyonu
│   └── config_loader.py        # Standart kütüphane / PyYAML config okuyucu
├── ui/
│   ├── web_hud.py              # Yerleşik HTML5 Canvas HUD + PC Kamera AR sunucusu
│   ├── hud_renderer.py         # Tkinter masaüstü / Pi HUD arayüzü
│   └── desktop_debug.py        # OpenCV webcam AR bindirme aracı
└── tests/
    └── test_pipeline.py        # 8 adet birim & uçtan uca doğrulama testi
```

---

## Gerçek Donanım Kurulumu (v1)

### İlk Aşama (Sadece PC ile Test)
* **HLK-LD2450** (24 GHz 3 hedef radar) + **CP2102 USB-TTL** + 4 pin bağlantı kablosu
* Bağlantı (lehimsiz): `5V → 5V`, `GND → GND`, `TX → RX`, `RX → TX`
* *(2. adım)* **RTL-SDR Blog V3** (anten kitli) — doğrudan PC USB portuna takılır.

### Tam Kask Prototipi (Taşınabilir)
* **Raspberry Pi 5** (4/8 GB) + Aktif Soğutucu + microSD + 27W PD Powerbank
* **BNO085 / BNO055** 9-eksen IMU (I2C: `SDA`, `SCL`, `3.3V`, `GND`)
* **2.8" HDMI IPS Ekran (480×640)** veya **0.39"–0.5" Micro OLED HDMI Vizör** + 45° yarı saydam yansıtıcı (beam splitter)

```bash
pip install -r requirements.txt
python3 main.py --mode hardware --view hud
```

---

## Yasal & Güvenlik Notu
Tüm donanım testleri yalnızca **lisanssız ISM bantlarında** yasal çıkış gücü sınırları içinde ve/veya **tamamen pasif alım** (`RTL-SDR`) modunda yapılmalıdır. Lisanslı frekanslarda veya yüksek güçle izinsiz RF yayını yapmak BTK mevzuatına aykırıdır.
