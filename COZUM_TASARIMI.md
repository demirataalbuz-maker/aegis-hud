# AegisHUD — Teknik İnceleme Cevabı ve Revize Çözüm Tasarımı

Bu belge, bağımsız kod ve fizik incelemesinde tespit edilen **9 teknik soruna** karşı hem yazılımda yapılan somut düzeltmeleri hem de fiziksel donanım tasarımındaki kalıcı mimari çözümleri özetler.

---

## 1. Sorun → Çözüm Eşleştirme Tablosu

| # | Tespit Edilen Sorun | Yazılımda Yapılan Düzeltme | Fiziksel / Donanım Çözümü |
| :-: | :--- | :--- | :--- |
| **1** | **Radar kaskta çalışmaz** *(LD2450 sabit montaj ister; IMU ötelemeyi düzeltmez)* | Varsayılan mod `mount_mode: stationary` yapıldı (`core/fusion.py`). | Radar kasktan çıkarıldı: **duvar/kapı önünde sabit tripod veya elde yaslanan tarayıcı kutusu** olarak konumlandırılır; ekrana kabloyla bağlanır. |
| **2** | **LD2450 nefes ölçmez, duran kişiyi kaybeder** | Sahte `NEFES` etiketi tamamen kaldırıldı (`sensors/radar_ld2450.py`). `tracker.py`'a harici statik varlık tutma desteği eklendi. | Aynı tarayıcı kutusuna **HLK-LD2410C** (~300 TL) eklenir (`sensors/radar_ld2410.py`): yürürken `LD2450` X-Y takip eder, kişi durunca `LD2410C` mesafe eşleşiyorsa hedef `SABIT VARLIK (LD2410)` olarak tutulur *(not: 24 GHz karşılıklı girişim riski aşağıda detaylandırıldı)*. |
| **3** | **RTL-SDR yön vermez, `gain="auto"`, FFT `mean`, 2.4 GHz görmez** | `gain_db: 28.0` sabit kazanç, `np.max` (peak) FFT kutulama, omni antende `bearing_deg=None` (`YAKINDA VERICI (YONSUZ)`) düzeltildi (`sensors/rf_rtlsdr.py`). | 2.4 GHz (Wi-Fi/BLE) için **pasif ESP32 dinleyici** (`sensors/rf_esp32_passive.py`, sıfır yayın + ortam modem eleme) eklendi. Kaba yön taraması istenirse standart çubuk anten yerine elde tutulan **PCB Log-Periodic (LPDA)** yönlü anten gerekir *(kapalı alanda multipath nedeniyle sadece kaba yön verir)*. |
| **4** | **Kalıcı multipath ayna hayaletleri & simülatör kendine karşı test oluyor** | Gerçek veri kaydetme/oynatma (**JSONL Record & Replay** — `sensors/radar_replay.py`) ve `--mode radar_only` eklendi. | Gerçek doğrulama simülatörle değil, sabit `LD2450` ile ahşap kapı arkasından alınan `--record` kayıtlarıyla ölçülecektir. Kalıcı ayna yansımaları için gerçek kayıtlara göre duvar dışlama bölgesi (*exclusion zone*) ve sinyal gücü önceliklendirmesi uygulanacaktır. |
| **5** | **HUD optiği eksik (kolimasyon lensi) & 2.8" IPS siyahta gri parlar** | `README.md` ve tasarım belgelerinde IPS vs. OLED farkı netleştirildi. | **İki net form faktörü** ayrıldı (aşağıda Bölüm 2): `2.8"` IPS ekran **göze takılmaz**, yalnızca **el tipi tarayıcı kutunun arka ekranı** olur. Tek göz kask HUD istenirse mutlaka **OLED + kolimasyon lensi** veya kendi lensli **Micro OLED HDMI vizör** kullanılır. |
| **6** | **IMU manyetometre sapması & ±180° hız sıçraması** | `BNO_REPORT_GAME_ROTATION_VECTOR` (manyetometresiz) ve `shortest_angle_diff_deg()` (±180° koruması) eklendi (`sensors/imu_bno085.py`). | Enkaz / betonarme demir yakınında manyetometresiz füzyon kullanılır; kafa uzun süre kullanıldığında oluşabilecek yavaş yaw kayması için tek tuşla `[R]` sıfırlama (recenter) korunur. |
| **7** | **Performans tablosu yüzdeleri kaynaksız** | Tablo açıkça **"Ölçülmemiş Ön Tahmin"** olarak işaretlendi; boş **Saha Ölçüm Günlüğü** eklendi. | İlk gerçek `HLK-LD2450` kapı/alçıpan testleri `--record` ile kaydedilip gerçek hata payı ve menzil değerleri ölçülerek tabloya yazılacaktır. |
| **8** | **v2 (1–3 GHz + NLJD) bütçe ve yasal (GPS/GSM/LTE) çelişkisi** | v2 iddiaları aktif v1 planından ayrılıp **Kapsam Dışı / İleri Laboratuvar Ar-Ge** olarak etiketlendi. | Aktif tüm v1 geliştirme **%100 yasal** sınırlar içinde tutulur: sertifikalı 24 GHz ISM radar modülleri + tamamen pasif alıcılar (`RTL-SDR`, pasif `ESP32`). |
| **9** | **"Anti-Jam" iddiası abartılı** | HUD ve belgelerdeki `"ANTI-JAM: AKTIF"` ifadesi **`WI-FI/BT YOK | KABLOLU HUD`** olarak düzeltildi. | Kablolu mimari 2.4/5.8 GHz kablosuz kopmayı önler; ancak 24 GHz aktif radar yayını tespit edilebilir ve 24 GHz karıştırıcısına karşı özel EH koruması iddia edilmez. |

---

## 2. Revize Fiziksel Form Faktörleri (İki Seçenek)

Eleştiriler ışığında `2.8"` IPS ekranı gözün önüne koyma hatasından vazgeçilerek iki temiz donanım mimarisi tanımlandı:

### Form Faktörü A — El Tipi / Tripodlu Duvar Tarayıcı *(v1 İçin En Risksiz & Önerilen)*
* **Yapı:** `HLK-LD2450` (+ opsiyonel `HLK-LD2410C`) ve `Raspberry Pi 5` küçük bir elde tutulan / tripoda oturan kutunun içine konur. **`2.8"` HDMI IPS ekran** doğrudan bu kutunun arkasına monte edilir.
* **Neden çok daha mantıklı?**
  * Radar duvara/tripoda sabit durur → sıfır kafa hareketi paraziti.
  * `2.8"` IPS ekran normal mesafeden (25–40 cm) okunur → sıfır göz odak sorunu, sıfır IPS gri arka ışık parlaması, sıfır kolimasyon lensi kalibrasyon derdi.
  * IMU gerektirmez → daha az parça, daha yüksek güvenilirlik.

### Form Faktörü B — Sabit Sensör Kutusu + Kablolu Tek Göz OLED HUD *(Kask Konsepti)*
* **Yapı:** Sensör kutusu yine duvar/kapı önünde **sabit** durur; kasktaki **OLED** (IPS değil!) tek göz vizöre **kabloyla** bağlanır.
* **Optik şartı:** Ekran ile 45° yarı saydam yansıtıcı (beam splitter) arasına sanal görüntüyü 1–2 m uzağa odaklayan **kolimasyon lensi** (veya kendi optiği tümleşik `0.39"`–`0.5"` Micro OLED HDMI vizör) zorunludur.
* **IMU rolü:** Kasktaki `BNO085` (`Game Rotation Vector`) yalnızca sabit radarın dünya koordinatlarını kullanıcının bakış yönüne göre ekrana izdüşürür.

---

## 3. Çift 24 GHz Radar (`LD2450` + `LD2410C`) ve Pasif 2.4 GHz `ESP32` Hakkında Dürüst Mühendislik Notları

1. **İki 24 GHz Radarın Birbirini Bozma Riski (Mutual Interference):**
   * `HLK-LD2450` ve `HLK-LD2410C` aynı 24.0–24.25 GHz ISM bandında senkronize olmayan FMCW taramalar yapar. Yan yana (1–2 cm mesafede) konduklarında karşılıklı girişim ve sahte mesafe sıçramaları oluşabilir.
   * **Önlem:** Fiziksel olarak kutunun iki ucuna (~15–20 cm ayrı) yerleştirip önce tek tek, sonra birlikte `--record` ile gürültü tabanı karşılaştırması yapılmalıdır. Girişim görülürse `LD2410C` yerine farklı frekansta bir statik varlık sensörü (örn. 60 GHz `MR60BHA1` — 24 GHz ile çakışmaz) tercih edilir.
2. **Statik Tutma Mantığının Sınırı (`core/tracker.py`):**
   * `LD2410C` yalnızca **mesafe** verir, açı/X-Y vermez. Bu yüzden yazılımımız `LD2450` hedefi kaybettiğinde yeni bir konum uydurmaz; yalnızca son bilinen onaylı hedefin mesafesi `LD2410C` statik mesafesiyle `±0.55 m` içinde uyuşuyorsa hedefi son bilinen konumda **`SABIT VARLIK (LD2410)`** etiketiyle tutar.
3. **Pasif 2.4 GHz `ESP32` Tarayıcı Sınırları (`sensors/rf_esp32_passive.py`):**
   * Promiscuous / pasif BLE tarama modunda sıfır yayın yapar.
   * Apartman ortamında onlarca komşu modemi görünür; bu yüzden **taban kalibrasyonu (ortam BSSID/MAC kara listesi)** ve **yüksek RSSI eşiği (varsayılan `-55 dBm`, yalnızca çok yakın cihazlar)** olmadan kullanılamaz.
   * Modern telefonlar ekran kapalıyken sürekli yayın yapmaz ve MAC adresi rastgeleleştirir; yani bu sensör de "her telefonu kesin bulur" iddiası taşımaz, yalnızca yakındaki aktif 2.4 GHz yayınlarını ek sinyal olarak sunar.

---

## 4. İlk Gerçek Saha Doğrulama Protokolü (Simülatörden Çıkış)

Kodun gerçek dünyadaki başarısını ölçmek için ilk fiziksel test adımları:
1. Yalnızca **`HLK-LD2450` + `CP2102`** bağlanır (`python3 main.py --mode radar_only --serial-port <PORT> --record logs/ahsap_kapi.jsonl`).
2. Radar ahşap oda kapısının önüne **tripod/masaya sabitlenir**; kapının arkasında 1 m, 2 m, 3 m, 4 m noktaları bantla işaretlenir.
3. Üç ayrı kayıt alınır: *(a) boş oda (yanlış alarm tabanı), (b) 1 kişi yürüme, (c) 1 kişi 15 saniye hareketsiz durma*.
4. Kayıtlar `--replay` ile tekrar oynatılıp gerçek ortalama konum hatası (cm), hayalet yansıma sıklığı ve duran kişiyi kaybetme süresi ölçülerek `README.md` tablosuna girilir.
