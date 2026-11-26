"""Einstellungen: Vorgaben, Laden und Speichern als JSON."""
from __future__ import annotations

import copy
import json
from dataclasses import asdict
from pathlib import Path

from .tracker import TrackerConfig

DEFAULTS = {
    "udp_port": 9876,
    # Name oder IP der Bridge, optional mit :Port. Leer = nur auf eingehende Daten warten.
    "bridge_host": "lidar-bridge.local",
    # Nummer der Anzeige, auf der projiziert wird (siehe --list-monitors). null = automatisch:
    # die erste Anzeige, die nicht die Hauptanzeige ist.
    "monitor": None,
    "mode": "touch",                    # "touch" oder "hit"
    "outputs": {"mouse": False, "touch": False, "tuio": False},
    "tuio": {"host": "127.0.0.1", "port": 3333},
    "hit": {"tap_ms": 80, "cooldown_ms": 400, "cooldown_radius_mm": 300},
    "calibration": {
        # Zielpunkte in Wand-Koordinaten (0…1). Die oberen liegen absichtlich bei 20 %
        # der Höhe: bei 3 m Wandhöhe sind das 2,4 m – mit gestrecktem Arm oder Stab erreichbar.
        "targets": [[0.1, 0.2], [0.9, 0.2], [0.9, 0.9], [0.1, 0.9]],
        "hold_scans": 8,
        "background_scans": 30,
        "h": None,                      # 3×3-Matrix Sensor → Wand, nach der Kalibrierung
        "size_mm": None,                # gemessene Breite und Höhe der Fläche
    },
    "tracking": asdict(TrackerConfig()),
    "view": {"rot_deg": 0.0, "flip": False},
}


def _merge(base: dict, extra: dict) -> dict:
    for k, v in extra.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _merge(base[k], v)
        else:
            base[k] = v
    return base


class Config:
    def __init__(self, path):
        self.path = Path(path)
        self.data = copy.deepcopy(DEFAULTS)
        self.load()

    def load(self) -> None:
        self.data = copy.deepcopy(DEFAULTS)
        if self.path.exists():
            with open(self.path, encoding="utf-8") as f:
                _merge(self.data, json.load(f))

    def save(self) -> None:
        tmp = self.path.with_suffix(".tmp")
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.data, f, indent=2, ensure_ascii=False)
        tmp.replace(self.path)

    @property
    def background_path(self) -> Path:
        return self.path.with_suffix(".background.npy")

    def __getitem__(self, key):
        return self.data[key]

    def __setitem__(self, key, value):
        self.data[key] = value
