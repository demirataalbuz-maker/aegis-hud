"""Pasif 2.4 GHz (Wi-Fi Probe / BLE) enkaz altı telefon sinyali izleyici.

Tamamen pasiftir (sıfır RF yayını — IMSI catcher DEĞİLDİR, %100 yasaldır).
Kurtarma ekibinin kendi telefonları ve çevre modemler taban kalibrasyonuyla (baseline)
elenir; yalnızca enkaz üzerinde çok yakından (-55 dBm üstü) gelen yeni aktif telefon
sinyalleri ek destek kanıtı olarak raporlanır.

Dürüst sınırlar:
- Kapalı veya pili bitmiş telefonu göremez.
- Modern telefonlar MAC adresini rastgeleleştirdiği için kesin kişi sayısı vermez.
- Standart PCB anten yön vermez (yalnızca yakınlık / RSSI bilgisi sunar).
"""

from __future__ import annotations

import json
import random
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Set


@dataclass
class PassivePhonePacket:
    mac_id: str
    proto: str       # "WIFI" | "BLE"
    channel: int
    rssi_dbm: float
    randomized_mac: bool = False


@dataclass
class PassivePhoneState:
    detected: bool
    strongest_rssi_dbm: Optional[float]
    proto: str
    candidate_count: int
    baseline_ignored_count: int
    status_label: str


class PassivePhoneFilter:
    """Kurtarma ekibi / çevre cihazlarını dışlayan yüksek-RSSI pasif süzgeç."""

    def __init__(self, rssi_threshold_dbm: float = -55.0):
        self.rssi_threshold_dbm = rssi_threshold_dbm
        self._baseline_macs: Set[str] = set()

    def calibrate_team_baseline(self, ambient_packets: Iterable[PassivePhonePacket]) -> int:
        self._baseline_macs = {p.mac_id.upper() for p in ambient_packets}
        return len(self._baseline_macs)

    def evaluate(self, live_packets: Iterable[PassivePhonePacket]) -> PassivePhoneState:
        close_new: Dict[str, PassivePhonePacket] = {}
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
            return PassivePhoneState(
                detected=False,
                strongest_rssi_dbm=None,
                proto="YOK",
                candidate_count=0,
                baseline_ignored_count=len(self._baseline_macs),
                status_label="YAKIN YENI TELEFON YOK",
            )

        strongest = max(close_new.values(), key=lambda p: p.rssi_dbm)
        return PassivePhoneState(
            detected=True,
            strongest_rssi_dbm=round(strongest.rssi_dbm, 1),
            proto=strongest.proto,
            candidate_count=len(close_new),
            baseline_ignored_count=len(self._baseline_macs),
            status_label=f"YAKIN {strongest.proto} SINYALI ({strongest.rssi_dbm:.0f} dBm, YONSUZ)",
        )


def parse_esp32_packet_line(line: str) -> Optional[PassivePhonePacket]:
    stripped = line.strip()
    if not stripped or not stripped.startswith("{"):
        return None
    try:
        obj = json.loads(stripped)
        return PassivePhonePacket(
            mac_id=str(obj["mac"]),
            proto=str(obj.get("proto", "BLE")).upper(),
            channel=int(obj.get("ch", 37)),
            rssi_dbm=float(obj["rssi"]),
            randomized_mac=bool(obj.get("rand", False)),
        )
    except (ValueError, KeyError, TypeError):
        return None


class SimPassivePhoneScanner:
    """Enkaz altında açık kalmış telefon ile ekip/çevre telefonlarını simüle eder."""

    def __init__(self, rssi_threshold_dbm: float = -55.0, seed: Optional[int] = 19):
        self._rng = random.Random(seed)
        self._filter = PassivePhoneFilter(rssi_threshold_dbm=rssi_threshold_dbm)
        self.survivor_phone_active = False

        # Kurtarma ekibinin telefonları başlangıçta taban listesine eklenir
        self._team_packets = [
            PassivePhonePacket("10:AF:AD:00:00:01", "BLE", 37, -42.0),
            PassivePhonePacket("10:AF:AD:00:00:02", "WIFI", 6, -46.0),
        ]
        self._filter.calibrate_team_baseline(self._team_packets)

    def calibrate_baseline(self) -> None:
        self._filter.calibrate_team_baseline(self._team_packets)

    def toggle_survivor_phone(self) -> bool:
        self.survivor_phone_active = not self.survivor_phone_active
        return self.survivor_phone_active

    def scan(self) -> PassivePhoneState:
        packets: List[PassivePhonePacket] = list(self._team_packets)
        # Uzak çevre telefonu (eşik altı -> elenmeli)
        packets.append(PassivePhonePacket("99:00:11:22:33:44", "WIFI", 1, -76.0 + self._rng.gauss(0.0, 2.0)))

        if self.survivor_phone_active:
            rssi = -48.5 + self._rng.gauss(0.0, 1.8)
            packets.append(PassivePhonePacket("CA:FE:00:00:00:01", "BLE", 38, rssi))

        return self._filter.evaluate(packets)
