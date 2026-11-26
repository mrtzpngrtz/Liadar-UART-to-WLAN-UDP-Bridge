"""Verbindet Empfang, Tracking, Kalibrierung und Ausgaben. Ohne Oberfläche benutzbar."""
from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import asdict

import numpy as np

from .config import Config
from .geometry import CalibrationSession, scan_cut_angle, view_orientation
from .outputs import ContactManager, Monitor, MouseOutput, OutputHub, TuioOutput, WinTouchOutput, list_monitors
from .receiver import LidarReceiver, Scan
from .tracker import FrameResult, Tracker, TrackerConfig

OUTPUT_NAMES = ("mouse", "touch", "tuio")


class Pipeline:
    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.lock = threading.RLock()
        self.tracker = Tracker(TrackerConfig.from_dict(cfg["tracking"]))
        self.monitors = list_monitors() or [Monitor(0, 0, 1920, 1080, True)]
        self.monitor_index = self._pick_monitor(cfg["monitor"])

        self.hub = OutputHub()
        self.hub.add("mouse", MouseOutput(self.screen_rect))
        self.hub.add("touch", WinTouchOutput(self.screen_rect))
        self.hub.add("tuio", TuioOutput(cfg["tuio"]["host"], int(cfg["tuio"]["port"])))
        self.messages: deque = deque(maxlen=6)      # Meldungen für die Anzeige: (Zeit, Text)
        for name in OUTPUT_NAMES:
            if cfg["outputs"].get(name):
                self.set_output(name, True)
        self.contacts = ContactManager(self.hub, cfg["mode"], **cfg["hit"])

        self.calib: CalibrationSession | None = None
        self._h_before = None
        self.result: FrameResult | None = None
        self.seq = 0
        self._scan_times: deque = deque(maxlen=30)
        self._bg_version = self.tracker.background.version

        self.tracker.background.load(cfg.background_path)
        self._bg_version = self.tracker.background.version
        self.receiver = LidarReceiver(int(cfg["udp_port"]), cfg["bridge_host"], self.on_scan)
        h = cfg["calibration"].get("h")
        if h is not None:
            self._apply_homography(np.asarray(h, dtype=np.float64))

    # ── Anzeige, auf der projiziert wird ──
    def _pick_monitor(self, wanted) -> int:
        if isinstance(wanted, int) and 0 <= wanted < len(self.monitors):
            return wanted
        for i, m in enumerate(self.monitors):
            if not m.primary:
                return i
        return 0

    def screen_rect(self) -> Monitor:
        return self.monitors[self.monitor_index]

    def next_monitor(self) -> None:
        with self.lock:
            self.hub.release_all()
            self.monitor_index = (self.monitor_index + 1) % len(self.monitors)
            self.cfg["monitor"] = self.monitor_index

    def say(self, text: str) -> None:
        self.messages.append((time.perf_counter(), text))

    # ── Datenfluss ──
    def start(self) -> None:
        self.receiver.start()

    def stop(self) -> None:
        self.receiver.stop()
        self.receiver.join(timeout=1.0)
        with self.lock:
            self.contacts.release_all()
            self.hub.release_all()

    def on_scan(self, scan: Scan) -> None:
        """Läuft im Empfangs-Thread: jeder Umlauf wird sofort ausgewertet und ausgegeben."""
        with self.lock:
            res = self.tracker.process(scan)
            if self.calib is not None:
                self.calib.update([(c.x, c.y) for c in res.clusters])
            else:
                self.contacts.handle(res.events, scan.t)
            self.result = res
            self.seq += 1
            self._scan_times.append(scan.t)

    def tick(self, t: float) -> None:
        """Regelmäßig aufrufen (≥ 20×/s): beendet Tipps, hält Ausgaben am Leben."""
        with self.lock:
            self.contacts.tick(t)
            bg = self.tracker.background
            if bg.version != self._bg_version:
                self._bg_version = bg.version
                if bg.learned:
                    bg.save(self.cfg.background_path)

    @property
    def scan_rate(self) -> float:
        ts = self._scan_times
        if len(ts) < 2 or ts[-1] <= ts[0]:
            return 0.0
        return (len(ts) - 1) / (ts[-1] - ts[0])

    # ── Bedienung ──
    def set_output(self, name: str, on: bool) -> None:
        with self.lock:
            err = self.hub.set_enabled(name, on)
            self.cfg["outputs"][name] = self.hub.enabled[name]
        label = self.hub.outputs[name].label
        self.say(f"{label}: {err}" if err else f"{label} {'ein' if on else 'aus'}")

    def set_mode(self, mode: str) -> None:
        with self.lock:
            self.contacts.set_mode(mode)
            self.tracker.tracks = []
            self.cfg["mode"] = mode

    def learn_background(self) -> None:
        with self.lock:
            self.contacts.release_all()
            self.tracker.background.start_learning(int(self.cfg["calibration"]["background_scans"]))

    def reload_tracking(self) -> None:
        """Einstellungen neu aus der Datei lesen (Tracking, Hit-Modus)."""
        with self.lock:
            self.cfg.load()
            self.tracker.cfg = TrackerConfig.from_dict(self.cfg["tracking"])
            hit = self.cfg["hit"]
            self.contacts.tap_s = hit["tap_ms"] / 1000.0
            self.contacts.cooldown_s = hit["cooldown_ms"] / 1000.0
            self.contacts.cooldown_radius = hit["cooldown_radius_mm"]

    # ── Kalibrierung ──
    def _apply_homography(self, h: np.ndarray) -> None:
        self.tracker.set_homography(h)
        self.receiver.set_cut(scan_cut_angle(h))
        rot, flip = view_orientation(h)
        self.cfg["view"] = {"rot_deg": rot, "flip": flip}

    def start_calibration(self) -> None:
        with self.lock:
            self.contacts.release_all()
            self._h_before = self.tracker.h
            self.tracker.set_homography(None)
            self.receiver.set_cut(0.0)
            c = self.cfg["calibration"]
            self.calib = CalibrationSession(c["targets"], int(c["hold_scans"]))

    def abort_calibration(self) -> None:
        with self.lock:
            self.calib = None
            if self._h_before is not None:
                self._apply_homography(self._h_before)

    def finish_calibration(self):
        """Ergebnis übernehmen und speichern. Gibt (Breite, Höhe) in mm zurück."""
        with self.lock:
            session, self.calib = self.calib, None
            h = session.result()
            size = session.measured_size_mm()
            self._apply_homography(h)
            self.cfg["calibration"]["h"] = h.tolist()
            self.cfg["calibration"]["size_mm"] = [round(size[0]), round(size[1])]
            self.save()
            return size

    def save(self) -> None:
        with self.lock:
            self.cfg["tracking"] = asdict(self.tracker.cfg)
            self.cfg["monitor"] = self.monitor_index
            self.cfg.save()
            if self.tracker.background.learned:
                self.tracker.background.save(self.cfg.background_path)


def run_headless(pipe: Pipeline) -> None:
    """Ohne Fenster laufen lassen (z. B. im Dauerbetrieb). Beenden mit Strg+C."""
    pipe.start()
    print(f"Warte auf LiDAR-Daten an UDP-Port {pipe.cfg['udp_port']} … (Strg+C beendet)")
    if pipe.tracker.h is None:
        print("Achtung: noch nicht kalibriert – ohne Kalibrierung gibt es keine Ausgabe.")
    last = time.perf_counter()
    try:
        while True:
            time.sleep(0.01)
            now = time.perf_counter()
            pipe.tick(now)
            if now - last >= 2.0:
                last = now
                st = pipe.receiver.stats
                if st.error:
                    print(st.error)
                    return
                print(f"{pipe.scan_rate:5.1f} Scans/s · {st.lost} Datagramme verloren · "
                      f"{pipe.receiver.parser.crc_errors} CRC-Fehler · {len(pipe.contacts.contacts)} Kontakte")
    except KeyboardInterrupt:
        pass
    finally:
        pipe.stop()
        pipe.save()
