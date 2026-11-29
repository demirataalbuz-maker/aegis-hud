// AegisSAR — Pasif 2.4 GHz (Wi-Fi + BLE) enkaz altı telefon yakınlık dinleyicisi (ESP32, Arduino)
//
// Ne yapar:
//   1) ~2 sn Wi-Fi promiscuous (yalnızca alma) modunda 1-13 kanalları gezer, yönetim
//      çerçevelerinden (beacon / probe request) gönderici adresini ve RSSI'yi toplar.
//   2) ~2 sn PASİF BLE taraması yapar (scan request göndermez).
//   3) Her cihaz için USB seri porta bir JSON satırı yazar:
//        {"mac":"h:1a2b3c4d","proto":"BLE","ch":37,"rssi":-48,"rand":true}
//
// Gizlilik: Ham MAC adresi cihazdan çıkmaz. Her açılışta rastgele bir tuzla (salt) 32-bit
// FNV-1a özeti gönderilir; aynı oturumda aynı cihaz aynı kimliği alır (taban listesi için yeterli).
//
// Yayın: Wi-Fi bağlantı kurmaz / tarama (probe) göndermez, BLE taraması pasiftir.
//
// Not: Bu sketch derlenip donanımda denenmemiştir. Arduino-ESP32 2.x ve 3.x çekirdeği hedeflenmiştir.

#include <WiFi.h>
#include "esp_wifi.h"
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>

static const uint32_t SERIAL_BAUD = 115200;
static const uint32_t WIFI_DWELL_MS = 150;   // kanal başına bekleme
static const uint8_t WIFI_MAX_CH = 13;       // TR/AB: 1-13
static const uint32_t BLE_SCAN_SEC = 2;
static const int MAX_ENTRIES = 64;

struct Entry {
  uint8_t mac[6];
  int8_t rssi;
  uint8_t ch;
  bool probe;  // istemci probe request'i mi (beacon değil)?
  bool used;
};

static Entry g_wifi[MAX_ENTRIES];
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t g_salt = 0;
static BLEScan* g_scan = nullptr;

static uint32_t hashMac(const uint8_t* mac) {
  uint32_t h = 2166136261u ^ g_salt;  // FNV-1a
  for (int i = 0; i < 6; i++) {
    h ^= mac[i];
    h *= 16777619u;
  }
  return h;
}

static void printDevice(const uint8_t* mac, const char* proto, int ch, int rssi, bool randomized) {
  Serial.printf("{\"mac\":\"h:%08lx\",\"proto\":\"%s\",\"ch\":%d,\"rssi\":%d,\"rand\":%s}\n",
                (unsigned long)hashMac(mac), proto, ch, rssi, randomized ? "true" : "false");
}

// Wi-Fi alma geri çağrısı: kesmede değil Wi-Fi görevi içinde çalışır, kısa tutulur
static void onWifiPacket(void* buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  const wifi_promiscuous_pkt_t* pkt = (const wifi_promiscuous_pkt_t*)buf;
  if (pkt->rx_ctrl.sig_len < 24) return;
  const uint8_t* addr2 = pkt->payload + 10;  // FC(2) + Duration(2) + Addr1(6)
  const bool isProbeReq = (pkt->payload[0] & 0xFC) == 0x40;  // tip 0 (mgmt), alt tip 4
  const int8_t rssi = pkt->rx_ctrl.rssi;
  const uint8_t ch = pkt->rx_ctrl.channel;

  portENTER_CRITICAL(&g_mux);
  int freeSlot = -1;
  for (int i = 0; i < MAX_ENTRIES; i++) {
    if (g_wifi[i].used) {
      if (memcmp(g_wifi[i].mac, addr2, 6) == 0) {
        if (rssi > g_wifi[i].rssi) g_wifi[i].rssi = rssi;
        freeSlot = -2;
        break;
      }
    } else if (freeSlot == -1) {
      freeSlot = i;
    }
  }
  if (freeSlot >= 0) {
    memcpy(g_wifi[freeSlot].mac, addr2, 6);
    g_wifi[freeSlot].rssi = rssi;
    g_wifi[freeSlot].ch = ch;
    g_wifi[freeSlot].probe = isProbeReq;
    g_wifi[freeSlot].used = true;
  }
  portEXIT_CRITICAL(&g_mux);
}

class PassiveBleCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    uint8_t mac[6];
    memcpy(mac, *dev.getAddress().getNative(), 6);
    const bool randomized = dev.getAddressType() != BLE_ADDR_TYPE_PUBLIC;
    printDevice(mac, "BLE", 37, dev.getRSSI(), randomized);
  }
};

static void wifiPhase() {
  portENTER_CRITICAL(&g_mux);
  memset(g_wifi, 0, sizeof(g_wifi));
  portEXIT_CRITICAL(&g_mux);

  esp_wifi_set_promiscuous(true);
  for (uint8_t ch = 1; ch <= WIFI_MAX_CH; ch++) {
    esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
    delay(WIFI_DWELL_MS);
  }
  esp_wifi_set_promiscuous(false);

  Entry snapshot[MAX_ENTRIES];
  portENTER_CRITICAL(&g_mux);
  memcpy(snapshot, g_wifi, sizeof(g_wifi));
  portEXIT_CRITICAL(&g_mux);

  for (int i = 0; i < MAX_ENTRIES; i++) {
    if (!snapshot[i].used) continue;
    // Yalnızca istemci probe request'lerinde yerel yönetimli bit rastgele MAC demektir;
    // modem beacon'ları (misafir/mesh BSSID'leri dahil) sabittir.
    const bool randomized = snapshot[i].probe && (snapshot[i].mac[0] & 0x02) != 0;
    printDevice(snapshot[i].mac, "WIFI", snapshot[i].ch, snapshot[i].rssi, randomized);
  }
}

static void blePhase() {
  g_scan->start(BLE_SCAN_SEC, false);  // bloklayan, pasif tarama
  g_scan->clearResults();
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  g_salt = esp_random();

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  wifi_promiscuous_filter_t filt = {};
  filt.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT;
  esp_wifi_set_promiscuous_filter(&filt);
  esp_wifi_set_promiscuous_rx_cb(&onWifiPacket);

  BLEDevice::init("");
  g_scan = BLEDevice::getScan();
  g_scan->setAdvertisedDeviceCallbacks(new PassiveBleCallbacks(), false);
  g_scan->setActiveScan(false);  // scan request gönderme
  g_scan->setInterval(100);
  g_scan->setWindow(99);
}

void loop() {
  wifiPhase();
  blePhase();
}
