# AegisSAR — Aşamalı Gerçek Donanım Listesi (BOM) & Mühendislik Notları

Aşağıdaki liste, enkaz altı kurtarma sistemini **en düşük riskle** 3 aşamada kurmak için hazırlanmıştır. Tüm parçalar **%100 yasal (sıfır RF yayını)** pasif sensörlerdir.

---

## Faz 1 — Çekirdek 4+1 Sismik & Akustik Dizi *(Önce Bununla Beton/Duvar Testi Yap!)*

| Parça | Önerilen Model | Adet | Görevi | Tahmini Maliyet |
| :--- | :--- | :-: | :--- | :---: |
| **Yer Titreşim Sensörü** | **SM-24** veya **GD-4.5** Jeofon *(bütçe başlangıcı için: yüksek hassasiyetli kontak piezo disk + ön amfi)* | 4 | Enkazın 4 köşesinden vurma, tıkırtı ve ses titreşimini yakalama | ~2.500 – 4.500 TL *(piezo ile ~600 TL)* |
| **Hava Referans Mikrofonu** | Standart dinamik veya elektret yönlü/omni mikrofon | 1 | Enkaz üstündeki jeneratör/ekip/rüzgâr gürültüsünü NLMS referansı olarak yakalama | ~250 – 500 TL |
| **Eşzamanlı 5+ Kanal Okuyucu** | **Seçenek A (Ses/Vurma bandı 30 Hz–4 kHz):** 6–8 kanallı USB ses arayüzü *(veya 4 kanallı ses kartı + 2. senkronize ADC)*<br>**Seçenek B (4.5 Hz'e inen gerçek sismik):** `ADS1256` / `ADS1274` 24-bit eşzamanlı ADC + 4× `INA128` enstrümantasyon amfisi | 1 | 4 jeofon + 1 referans mikrofonu **aynı saatle (eşzamanlı)** örnekleme | ~2.500 – 5.500 TL |
| **Kablo & Kulaklık** | 10–15 m blendajlı (ekranlı) ses/enstrüman kablosu × 4 + kapalı tip kulaklık | 1 set | Düşük gürültülü sensör hattı ve temizlenmiş sesi canlı dinleme | ~800 – 1.500 TL |

> **Önemli Elektronik Notu (Ses Kartı vs. 24-bit ADC):**
> Çoğu standart USB ses kartı ~20 Hz altında yüksek geçiren filtreyle (AC coupling) kesme yapar. İnsan tıklaması ve konuşma enerjisi zaten **30 Hz – 3 kHz** arasında olduğu için ses kartı vurma/ses tespitinde harika çalışır. Ancak 4.5–20 Hz arası çok düşük frekanslı sismik titreşimleri de görmek istersen DC-bağlı **24-bit ADC + `INA128` ön amfi** devresi gerekir.

---

## Faz 2 — Yaşam Üçgeni Boşluk Probu *(Baygın Kazazedeler İçin)*

| Parça | Önerilen Model | Adet | Görevi | Tahmini Maliyet |
| :--- | :--- | :-: | :--- | :---: |
| **CO₂ Sensörü** | **Sensirion SCD40** (veya SCD41) I2C modülü | 1 | Kapalı boşlukta nefes kaynaklı CO₂ artışını (400–40.000 ppm) ölçme | ~700 – 1.200 TL |
| **Termal Sensör** | **Melexis MLX90640** (32×24, 55° veya 110° FOV, I2C) | 1 | Karanlık boşlukta 30–39°C vücut ısısı ile >43°C yangın/sıcak boruyu ayırma | ~2.200 – 3.500 TL |
| **Yılan Kamera** | 5 m su geçirmez LED'li USB endoskop kamera | 1 | Çatlak içini operatöre canlı gösterme ve görsel doğrulama | ~500 – 1.000 TL |
| **Taşıyıcı Çubuk** | 3–5 m esnek fiberglas kılavuz teli / çubuk + I2C tampon (`PCA9615` diferansiyel I2C genişletici) | 1 | **Kritik:** Standart I2C 3–5 m kabloda bozulur; prob ucundaki `SCD40` ve `MLX90640` için mutlaka diferansiyel I2C (`PCA9615` / QwiicBus) veya prob ucunda minik bir MCU (ESP32/RP2040 → RS485/UART) kullanılmalıdır! | ~400 – 900 TL |

---

## Faz 3 — Bağımsız Saha Çantası & Pasif Telefon İzi

| Parça | Önerilen Model | Adet | Görevi | Tahmini Maliyet |
| :--- | :--- | :-: | :--- | :---: |
| **Saha İşlemcisi** | **Raspberry Pi 5** (4/8 GB) + Aktif Soğutucu *(ilk testlerde mevcut laptop yeterli)* | 1 | Tüm DSP, kayıt ve web arayüzünü sahada çalıştırma | ~3.500 – 5.000 TL |
| **Saha Ekranı** | 5"–7" parlak HDMI dokunmatik ekran *(veya mevcut tablet/laptop)* | 1 | Enkaz başında 4 panelli haritayı rahat okuma | ~2.000 – 3.500 TL |
| **Pasif 2.4 GHz Modül** | **ESP32-WROOM / ESP32-S3** (sadece pasif dinleme firmware'i) | 1 | Ekip telefonlarını dışlayarak yakındaki açık telefonların Wi-Fi/BLE izini görme | ~200 – 350 TL |
| **Güç & Çanta** | 20.000 mAh PD Powerbank (veya 12V LiFePO4 + 5V/5A regülatör) + IP65 sert saha çantası | 1 | Sahada 6–8 saat kesintisiz, toz/yağmur korumalı çalışma | ~2.000 – 3.500 TL |
