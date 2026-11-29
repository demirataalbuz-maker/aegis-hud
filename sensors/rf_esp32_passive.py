"""Pasif 2.4 GHz (Wi-Fi / BLE) yakınlık tarayıcı ayrıştırıcısı (ESP32 yardımcı modülü için).

RTL-SDR ~1.7 GHz üstünü dinleyemediği için 2.4 GHz bandındaki aktif Wi-Fi/BLE cihazlarını
hiç yayın yapmadan (promiscuous / pasif tarama) görmek üzere ESP32'den USB seri porttan
gelen JSON satırlarını işler.

Gerçekçi kısıtlar:
- Standart PCB anten yön vermez (yalnızca RSSI tabanlı yakınlık tahmini verir).
- Apartman ortamında komşu modemlerden gelen sürekli sinyaller kalibrasyon sırasında
  ortam listesine (baseline) eklenerek elenir; yalnızca eşik üstü (ör. > -55 dBm)
  yeni/çok yakın kaynaklar uyarı üretir.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Set


@dataclass
class Passive24GHzPacket:
    mac_id: str          # BSSID / cihaz adresi (veya anonimleştirilmiş kimlik)
    proto: str           # "WIFI" | "BLE"
    channel: int
    rssi_dbm: float


@dataclass
class Passive24GHzAlert:
    detected: bool
    strongest_rssi_dbm: Optional[float]
    proto: str
    new_close_devices: int
    source_label: str


class Passive24GHzFilter:
    """Ortam modemlerini (baseline) eleyen ve yalnızca çok yakın yeni 2.4 GHz kaynakları bildiren süzgeç."""

    def __init__(self, rssi_threshold_dbm: float = -55.0):
        self.rssi_threshold_dbm = rssi_threshold_dbm
        self._baseline_macs: Set[str] = set()

    def calibrate_ambient(self, ambient_packets: Iterable[Passive24GHzPacket]) -> int:
        """Boş/normal ortamda görülen sabit modem ve cihazları taban listesine ekle."""
        self._baseline_macs = {p.mac_id.upper() for p in ambient_packets}
        return len(self._baseline_macs)

    def evaluate(self, live_packets: Iterable[Passive24GHzPacket]) -> Passive24GHzAlert:
        close_new: Dict[str, Passive24GHzPacket] = {}
        for pkt in live_packets:
            mac = pkt.mac_id.upper()
            if mac in self._baseline_macs:
                continue
            if pkt.rssi_dbm < self.rssi_threshold_dbm:
                continue
            prev = close_new.get(mac)
            if prev is None or pkt.rssi_dbm > prev.rssi_dbm:
                close_new[mac] = pkt

        if not close_new:
            return Passive24GHzAlert(
                detected=False,
                strongest_rssi_dbm=None,
                proto="YOK",
                new_close_devices=0,
                source_label="2.4 GHz TEMIZ",
            )

        strongest = max(close_new.values(), key=lambda p: p.rssi_dbm)
        return Passive24GHzAlert(
            detected=True,
            strongest_rssi_dbm=round(strongest.rssi_dbm, 1),
            proto=strongest.proto,
            new_close_devices=len(close_new),
            source_label=f"YAKIN 2.4GHz {strongest.proto} (YONSUZ)",
        )


def parse_esp32_json_line(line: str) -> Optional[Passive24GHzPacket]:
    """ESP32 seri portundan gelen JSON satırını ayrıştır: {'mac': 'AA:BB..', 'proto': 'BLE', 'ch': 37, 'rssi': -48}."""
    stripped = line.strip()
    if not stripped or not stripped.startswith("{"):
        return None
    try:
        obj = json.loads(stripped)
        return Passive24GHzPacket(
            mac_id=str(obj["mac"]),
            proto=str(obj.get("proto", "WIFI")).upper(),
            channel=int(obj.get("ch", 0)),
            rssi_dbm=float(obj["rssi"]),
        )
    except (ValueError, KeyError, TypeError):
        return None
