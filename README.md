# AegisHUD — Duvar Arkası Algılama & Tek Göz HUD Prototipi

**AegisHUD**, sabit konumlandırılmış **24 GHz mmWave radar (`HLK-LD2450`)**, pasif **RF verici tarayıcısı (`RTL-SDR`)** ve **kablolu tek göz HUD** ekranını bir araya getiren açık kaynaklı mühendislik prototipidir.

Proje **Wi-Fi / Bluetooth kullanmaz** (sensör–işlemci–ekran arası tamamen kabloludur) ve hem **sıfır kurulumlu Web HUD + PC Kamera simülatörü**, hem de gerçek `HLK-LD2450` verisini **kaydetme / tekrar oynatma (`--record` / `--replay`)** altyapısı içerir.

> **Teknik İnceleme Cevabı ve Revize Donanım Çözümleri:** Sabit sensör kutusu vs. el tipi `2.8"` IPS tarayıcı, çift radar (`LD2450 + LD2410C`) statik varlık tutma + girişim notları, pasif 2.4 GHz `ESP32` tarayıcı ve optik/yasal düzeltmelerin tamamı [COZUM_TASARIMI.md](COZUM_TASARIMI.md) dosyasında belgelenmiştir.

---

## Kritik Mimari Karar: Radar Neden Kaskta Değil, Sabit Durmalı?

`HLK-LD2450` sabit montaj (arka plan çıkarımı) için üretilmiş bir radardır. Kafaya takılıp yüründüğünde duvar dahil her yüzey radara "hareketli hedef" gibi görünür; IMU yalnızca dönüşü (yaw/pitch) ölçer, ötelemeyi (adım/kayma) düzeltemez.

Bu nedenle AegisHUD'da varsayılan ve önerilen mimari **`mount_mode: stationary`** modudur:
* **Radar (`HLK-LD2450`):** Duvar önüne / tripoda **sabit** yerleştirilir ve işlem birimine **kabloyla** bağlanır.
* **Kask / Gözlük (`BNO085` Game Rotation Vector + Tek Göz HUD):** Kafa yönünü okuyarak sabit radarın bulduğu dünya koordinatlarını gözündeki HUD'a doğru açıyla izdüşürür.
* *(Alternatif `head_stop_and_scan` modu kodda mevcuttur; yalnızca tam hareketsiz durup tarama deneyleri içindir.)*

```mermaid
flowchart LR
    subgraph FIXED["Sabit Sensör Ünitesi (Tripod / Duvar Önü)"]
        R1["HLK-LD2450 (24 GHz Radar — Sabit Dünya Çerçevesi)"]
        R2["RTL-SDR Blog V3 (Pasif RF, Sabit Kazanç, Yönsüz)"]
    end

    subgraph CORE["İşleme Birimi (PC / Raspberry Pi 5 — Kablolu)"]
        TRK["2B Kalman Takibi + Kayıt/Oynatma (JSONL)"]
        FUS["Sensör Füzyonu (Radar + RF + IMU)"]
        HUD["HUD Çizici (Tam Siyah Arka Plan)"]
    end

    subgraph HEAD["Tek Göz HUD (Kablolu)"]
        IMU["BNO085 IMU (Game Rotation Vector — Manyetometresiz)"]
        OPT["OLED / Micro OLED + Kolimasyon Lensi + 45° Beam Splitter"]
    end

    R1 --> TRK
    TRK --> FUS
    R2 --> FUS
    IMU --> FUS
    FUS --> HUD
    HUD --> OPT
```

---

## Fiziksel Sınırlar ve Dürüst Kapsam

### 1. v1 Gerçekçi Yetenekler ve Bilinen Kısıtlar

| Bileşen | Gerçekte Yapabildiği | Bilinen Fiziksel / Donanımsal Sınır |
| :--- | :--- | :--- |
| **`HLK-LD2450` (24 GHz)** | Sabit durduğunda karanlık, duman, plastik, ahşap kapı ve tek kat alçıpan arkasında **hareketli 1–3 insanın X/Y konum ve hızı** | **Nefes/nabız ölçmez.** Tamamen kıpırdamadan duran kişiyi zamanla kaybedebilir. Kalın beton, betonarme ve çelik kapıyı **delmez**. |
| **`RTL-SDR V3` (Pasif RF)** | Sabit kazanç + FFT tepe (`max`) taramasıyla ~24 MHz–1.7 GHz bandında **yakında aktif verici var** uyarısı | Standart çubuk anten **yön vermez** (`YÖNSÜZ`). 2.4 GHz Wi-Fi/Bluetooth'u **görmez**. 433 MHz'te araç/kapı kumandalarından yanlış alarm gelebilir. Kapalı/pilsiz devreleri algılamaz. |
| **Kalman Filtresi (`min_hits=3`)** | Sensör gürültüsünü yumuşatır ve tek karelik rastgele parazitleri eler | Gerçek dünyada hedefle birlikte hareket eden **kalıcı ayna (multipath) yansımalarını** tek başına eleyemez. |
| **Tek Göz HUD Optiği** | Siyah (`#000000`) pikseller yarı saydam aynada şeffaf görünür | Göz 3–5 cm mesafeye odaklanamadığı için araya **kolimasyon / büyüteç lensi şarttır**. IPS ekran arka ışığı siyahta hafif gri parlama yapar; net şeffaflık için **OLED / Micro OLED** tercih edilmelidir. |
| **Kablolu Bağlantı (Wi-Fi Yok)** | Wi-Fi/Bluetooth kullanmadığı için 2.4/5.8 GHz kablosuz bağlantı kopması yaşamaz | Bu bir "elektronik harp anti-jam koruması" değildir; 24 GHz radar yayını aktif olduğu için tespit edilebilir ve 24 GHz'e özel bir karıştırıcıya karşı ek koruması yoktur. |

### 2. v1 (`HLK-LD2450` — 24 GHz) Engel Performansı *(Ölçülmemiş Teorik Tahmin)*

> Aşağıdaki değerler literatür ve 24 GHz RF zayıflamasına dayanan **ön tahminlerdir**, henüz saha ölçümü değildir. Gerçek donanım geldiğinde `--record` ile veri kaydedip aşağıdaki **Saha Ölçüm Günlüğü** doldurulacaktır.

| Engel Tipi | Teorik Beklenti *(Tahmin)* | Beklenen Menzil *(Tahmin)* | Gerçek Ölçüm Sonucu |
| :--- | :---: | :---: | :---: |
| Karanlık / Duman / Plastik / Cam | %85 – 95 | 5 – 6 m | *Henüz ölçülmedi* |
| Ahşap oda kapısı / Tek kat alçıpan | %65 – 80 | 3 – 4.5 m | *Henüz ölçülmedi* |
| Metal profilli alçıpan / İnce tuğla | %20 – 40 | 1 – 2 m | *Henüz ölçülmedi* |
| Kalın beton duvar / Deprem enkazı / Çelik kapı | **%0** | **0 m** | *24 GHz fiziksel olarak geçmez* |

### 3. v2 (İleri Ar-Ge) Neden Hobi Bütçesi ve Yasal Açıdan Ayrı Bir Aşamadır?
* **Kalın Beton / Enkaz Radarı:** 1–3 GHz aralığında **GPS (1575 MHz)** ve **GSM/LTE** bantları yer alır. Bu aralıkta lisanssız aktif RF yayını yapmak **yasaktır**; bu tür taramalar yalnızca yasal izinli laboratuvar/ekranlı ortam veya yasal ISM/UWB regülasyon maskeleri içinde yapılabilir. Ayrıca `PlutoSDR`'nin anlık bant genişliği sınırlı (~20–56 MHz) olduğundan geniş taramalar yavaştır ve 2 antenle yön değil yalnızca mesafe/mikro-Doppler alınır.
* **Kapalı Elektronik Devre (NLJD):** Gerçek NLJD için birkaç mW'lık SDR değil, watt seviyesine yakın çok temiz (harmonik sızıntısız) verici ve keskin RF filtreler gerekir; menzili ~0.5–1.5 m civarıdır ve kasktan uzaktan değil, elde gezdirilen yakın alan probu olarak kullanılır.

---

## Hemen Çalıştır (Sıfır Kurulum!)

```bash
git clone https://github.com/demirataalbuz-maker/aegis-hud.git
cd aegis-hud

# 1. Canlı Web HUD + PC Kamera AR + Kuşbakışı Radar + RF Spektrum Simülatörü
python3 main.py

# 2. Tam siyah (prizma / kolimasyon lensi uyumlu) Tek Göz HUD modu
python3 main.py --view hud

# 3. Gerçek HLK-LD2450 ile PC'de sabit duvar testi + veriyi diske kaydetme
python3 main.py --mode radar_only --serial-port /dev/cu.usbserial-0001 --record logs/kapi_testi.jsonl

# 4. Kaydedilmiş gerçek kapı/duvar verisini simülatör yerine tekrar oynatma (Replay)
python3 main.py --replay logs/kapi_testi.jsonl

# 5. Birim & entegrasyon testleri (15 test — simülatör ve protokol doğrulaması)
python3 -m unittest discover -s tests -v
```

### Canlı Arayüz Kontrolleri
* `[V]` PC Kamerası Aç/Kapat *(canlı kameranın üstüne şeffaf HUD bindirme)*
* `[A]` / `[D]` ve `[W]` / `[S]` Kafa yönünü çevir / eğ (`[R]` ortala)
* `[M]` Çift Panel Debug ↔ Tam Siyah Tek Göz HUD
* `[E]` Aktif RF vericisini aç/kapat | `[N]` v2 NLJD (`2f0`/`3f0`) simülasyonu | `[J]` 2.4 GHz parazit testi
* `[G]` Tek karelik parazit ekle | `[C]` RF taban gürültüsünü kalibre et

---

## İlk Fiziksel Doğrulama Planı (Önerilen Başlangıç)
1. Yalnızca **`HLK-LD2450`** + **`CP2102` USB-TTL** + 4 pin kablo ile başla (`5V→5V`, `GND→GND`, `TX→RX`, `RX→TX`).
2. Radarı ahşap kapı veya alçıpan önünde **tripod/masaya sabitle**.
3. `python3 main.py --mode radar_only --record logs/kapi_testi.jsonl` ile 1–4 metre arası gerçek yürüyüş ve sabit durma verisi kaydet.
4. Kaydı `--replay` ile oynatıp gerçek konum hatasını ve hayalet yansıma oranını ölçerek yukarıdaki tabloyu gerçek verilerle güncelle.

---

## Yasal & Güvenlik Notu
Tüm donanım testleri yalnızca **lisanssız ISM bantlarında** yasal güç sınırları içinde (ör. sertifikalı 24 GHz modüller) veya **tamamen pasif alım** (`RTL-SDR`) modunda yapılmalıdır. Lisanslı frekanslarda (GPS/GSM/LTE vb.) izinsiz RF yayını yapmak yasaktır.
