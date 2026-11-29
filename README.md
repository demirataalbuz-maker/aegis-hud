# AegisSAR — Enkaz Altı Canlı Tespit & Kurtarma Sistemi

**AegisSAR**, deprem sonrası çökmüş betonarme binaların altında kalan insanları **hayatta oldukları kritik ilk saatlerde** tespit etmek için tasarlanmış, **%100 yasal (sıfır RF yayını)**, **3 katmanlı çoklu sensör** arama-kurtarma sistemidir.

Eski "kask + 24 GHz radar" yaklaşımı, 24 GHz dalgaların kalın betonarme ve inşaat demirini delemediği gerekçesiyle tamamen terk edilmiştir. AegisSAR, doğrudan **gerçek deprem enkazının fiziğine** (ses/titreşim iletimi + yaşam üçgeni boşlukları + pasif cihaz izleri) dayanır.

---

## Sistem Mimarisi (3 Bağımsız Algılama Katmanı)

Tek bir sensör tüm kazazedeleri bulamaz: bilinci açık kazazede vurabilir ama baygın kazazede hiç ses çıkaramaz. AegisSAR bu yüzden üç tamamlayıcı katmanı tek bir **Saha Kontrol İstasyonunda** birleştirir:

```mermaid
flowchart LR
    subgraph L1["Katman 1: 4+1 Sismik/Akustik Dizi (Bilinçli Kazazede)"]
        G["4x Jeofon (SM-24 / GD-4.5 — Enkazın 4 Köşesi)"]
        REF["1x Hava Referans Mikrofonu (Dış Gürültü)"]
    end

    subgraph L2["Katman 2: Yaşam Üçgeni Boşluk Probu (Baygın Kazazede)"]
        CO2["SCD40 CO2 Sensörü (Nefes Artışı)"]
        TH["MLX90640 32x24 Termal (İnsan vs. Yangın Ayrımı)"]
        CAM["Esnek Endoskop Kamera + Mikrofon"]
    end

    subgraph L3["Katman 3: Ek Destek (Pasif RF — Sıfır Yayın)"]
        ESP["ESP32 Pasif 2.4 GHz (Wi-Fi Probe / BLE)"]
    end

    subgraph CORE["Saha İstasyonu (PC / Raspberry Pi 5 — Kablolu)"]
        DSP["Butterworth + NLMS Gürültü İptali + STA/LTA Ritmik Vuruş"]
        LOC["2B Öncelik Sektörü Haritası (Enerji + Varış Sırası)"]
        FUS["Şeffaf Kurtarma Öncelik Motoru (0-100 + Tehlike Uyarıları)"]
    end

    subgraph UI["Operatör Arayüzü"]
        DASH["Canlı Saha Kontrol Paneli + Temiz Kulaklık Sesi + WAV Kayıt"]
    end

    G --> DSP
    REF --> DSP
    DSP --> LOC
    LOC --> FUS
    CO2 --> FUS
    TH --> FUS
    CAM --> DASH
    ESP --> FUS
    FUS --> DASH
```

---

## Her Katman Ne Yapar ve Fiziksel Sınırları Nelerdir?

### 1. Katman 1 — 4+1 Kanallı Sismik & Akustik Dizi *(Ana Omurga)*
* **Neden beton enkazda çalışır?** Beton ve inşaat demiri radyo dalgalarını keser, ama mekanik vurma ve ses titreşimlerini metrelerce güçlü şekilde iletir.
* **Adaptif Gürültü İptali (`dsp/nlms.py`):** 5. kanal (havaya dönük referans mikrofonu) enkaz üstündeki jeneratör, rüzgâr ve kurtarma ekibi konuşmalarını yakalar; **NLMS** algoritması bu dış gürültüyü 4 jeofondan uyarlamalı olarak çıkarır.
* **Ritmik Vuruş Sınıflandırıcı (`dsp/knock_detector.py`):** Sismolojik **STA/LTA** darbe dedektörü + ölü süre (*refractory period*) kullanarak, enkaz oturmasından gelen tekil çıtırtıları (`TEKIL CITIRTI`) kazazedenin yaptığı ardışık ritmik vuruşlardan (`RITMIK INSAN VURUSU`, 3+ vuruş) ayırır.
* **Dürüst Konumlandırma (`dsp/sector_locator.py`):** Kırık betonarme molozda ses hızı her yerde aynı değildir (betonda ~3.500 m/s, hava boşluğunda 343 m/s). Bu yüzden sahte "±5 cm tam nokta" iddia edilmez; darbe enerjisi + varış sırası birleştirilerek **Öncelikli Kazı Sektörü** ve dürüst **±0.85–2.2 m belirsizlik yarıçapı** verilir.
* **Kablolu Senkronizasyon:** 4 jeofon + 1 referans mikrofon tek eşzamanlı 5 kanallı ADC/ses arayüzüne kabloyla bağlanır; zaman senkronizasyonu ek donanım olmadan garanti edilir.

### 2. Katman 2 — Yaşam Üçgeni Boşluk Probu *(Baygın Kazazedeler İçin)*
* **Neden şart?** Bilinci kapalı kazazede taş vuramaz; jeofonlar tamamen sessiz kalır.
* **`SCD40` CO₂ Sensörü (`sensors/void_probe.py`):** Gerçek Sensirion **CRC-8** doğrulamalı I2C çözücü içerir. Kapalı enkaz boşluğunda nefes veren insan CO₂ seviyesini dış hava (~420 ppm) üstüne hızla çıkarır.
* **`MLX90640` 32×24 Termal + Yangın Koruması:** Giysili/tozlu insan yüzey sıcaklığı (**30–39.5°C**) bağlı piksel kümelerini tespit eder. **Kritik güvenlik kuralı:** Boşlukta `>= 43°C` sıcak kaynak (yangın/sıcak boru) varsa sistem bunu insanla karıştırmaz, CO₂ artışını insan kanıtı saymaz ve **`TEHLIKE (YANGIN/ISI)`** uyarısı verir.
* **Fiziksel sınır:** Katı betonun arkasını göremez; enkazdaki mevcut çatlak ve boşluklardan esnek çubukla uzatılmak üzere tasarlanmıştır.

### 3. Katman 3 — Pasif 2.4 GHz Telefon İzi *(Destek Kanıtı)*
* `ESP32` pasif dinleme (`sensors/passive_phone.py`): **Hiç sinyal yaymaz** (IMSI catcher değildir, %100 yasaldır). Kurtarma ekibinin telefonları taban (baseline) olarak dışlanır; yalnızca çok yakın (`> -55 dBm`) yeni aktif Wi-Fi/BLE sinyalleri ek kanıt olarak gösterilir.
* **Fiziksel sınır:** Kapalı/pilsiz telefonu görmez, MAC rastgeleleştirmesi yüzünden kesin kişi sayısı ve standart antenle yön vermez.

---

## Hemen Çalıştır (Sıfır Kurulum!)

Python 3 standart kütüphanesiyle **hiçbir paket kurmadan** canlı saha simülatörünü, DSP motorunu ve WAV kayıt/oynatma altyapısını hemen çalıştırabilirsin:

```bash
git clone https://github.com/demirataalbuz-maker/aegis-hud.git
cd aegis-hud

# 1. Canlı 4 panelli AegisSAR Saha Kontrol Paneli (http://127.0.0.1:8765)
python3 main.py

# 2. Pencere açmadan uçtan uca DSP + Boşluk Probu + Pasif RF doğrulaması
python3 main.py --headless-test

# 3. 5 kanallı gerçek/simüle sismik oturumu standart .wav olarak kaydet ve tekrar oynat
python3 main.py --record-wav logs/enkaz_test.wav
python3 main.py --replay-wav logs/enkaz_test.wav

# 4. Birim & entegrasyon testleri (10 kapsamlı test)
python3 -m unittest discover -s tests -v
```

### Canlı Panel Senaryo Kontrolleri
* `[1]` S2 yakınından **3'lü ritmik insan vuruşu** *(tık-tık-tık)* gönder
* `[2]` **Tekil enkaz oturma çıtırtısı** gönder *(yanlış alarm eleme testi)*
* `[3]` Dış ortam **jeneratör/iş makinesi gürültüsünü** aç/kapat
* `[4]` Boşluk probunu **baygın kazazede boşluğuna** uzat *(CO₂ yükselmesi + 35°C termal)*
* `[5]` Boşluk probunu **yangın / sıcak boru noktasına** uzat *(>43°C tehlike ayrımı testi)*
* `[6]` Boşluk probunu dış havaya çıkar | `[7]` Enkaz altı telefon sinyali | `[8]` **NLMS** aç/kapat | `[C]` Kalibre et

---

## Klasör Yapısı

```text
├── config.yaml                 # Jeofon koordinatları, DSP kesim frekansları ve eşikler
├── main.py                     # Ana çalıştırıcı (sim, hardware, --record-wav, --replay-wav)
├── DONANIM_LISTESI.md          # Aşamalı gerçek Türkiye malzeme listesi ve ADC/kablolama notları
├── dsp/
│   ├── filters.py              # 2+2 kaskad Butterworth biquad bant geçiren süzgeç
│   ├── nlms.py                 # Hava referans mikrofonlu NLMS adaptif gürültü iptali
│   ├── knock_detector.py       # STA/LTA darbe dedektörü + ritmik insan vuruşu sınıflandırıcı
│   └── sector_locator.py       # Heterojen moloz için enerji + varış sırası 2B ısı haritası
├── sensors/
│   ├── seismic.py              # 4+1 kanal sismik simülatör, 5-kanal WAV kayıt/oynatma & sounddevice
│   ├── void_probe.py           # SCD40 (CRC-8) CO2 + MLX90640 32x24 termal insan/yangın analizi
│   └── passive_phone.py        # ESP32 pasif 2.4 GHz (ekip telefonu taban elemeli) tarayıcı
├── core/
│   ├── config_loader.py        # Sıfır bağımlılıklı YAML okuyucu
│   └── rescue_fusion.py        # Şeffaf 0-100 kurtarma öncelik skoru & yangın güvenlik mantığı
├── ui/
│   └── sar_web_ui.py           # 4 panelli HTML5 Canvas canlı saha kontrol arayüzü
└── tests/
    └── test_aegis_sar.py       # Butterworth, NLMS >12 dB, STA/LTA, CRC-8, Termal & WAV testleri
```

---

## İlk Gerçek Saha Doğrulama Planı (Beton / Moloz Testi)
Simülatör yalnızca algoritmanın doğru kodlandığını kanıtlar; gerçek kurtarma performansı fiziksel testle doğrulanmalıdır:
1. 4 adet jeofon (veya başlangıç masası testi için 4 kontak piezo + ön amfi) + 1 hava referans mikrofonunu beton zemin veya bahçe moloz/duvar düzeninde 3×3 m kareye yerleştir.
2. Yanında yüksek sesli gürültü (hoparlörden jeneratör/konuşma sesi) açarken 3–5 m öteden beton/boruya hafifçe 3 kez tıklat ve `--record-wav logs/beton_test1.wav` ile kaydet.
3. Aynı kaydı NLMS açık/kapalı `--replay-wav` ile analiz ederek gerçek gürültü azaltma (dB), doğru sektör oranı ve yanlış alarm sayısını raporla.

---

## Yasal & Güvenlik Notu
AegisSAR'ın tüm katmanları **tamamen pasiftir (sıfır RF yayını)**; hiçbir frekans lisansı veya BTK izni gerektirmez. Sistem kurtarma operatörüne **karar destek** sağlar; kazı ve tahliye kararları her zaman saha ekibinin görsel/işitsel doğrulamasıyla verilmelidir.
