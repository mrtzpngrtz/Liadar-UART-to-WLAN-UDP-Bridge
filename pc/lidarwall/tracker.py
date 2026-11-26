"""Vom Scan zum Kontakt: Hintergrund abziehen, Punkte gruppieren, Objekte verfolgen."""
from __future__ import annotations

import time
import warnings
from dataclasses import dataclass, field

import numpy as np

from .geometry import apply_h, polar_to_xy
from .receiver import Scan


@dataclass
class TrackerConfig:
    # Messpunkte
    min_range_mm: float = 60.0          # näher = Halterung / Sensorgehäuse
    max_range_mm: float = 8000.0
    min_intensity: int = 0
    # Hintergrund
    bg_margin_mm: float = 50.0          # so viel näher als der Hintergrund muss ein Punkt sein …
    bg_margin_rel: float = 0.01         # … plus dieser Anteil der Entfernung
    bg_dilate_bins: int = 2             # Nachbarwinkel mitprüfen (Kanten flattern)
    # Gruppierung
    cluster_gap_mm: float = 70.0        # größerer Abstand = neues Objekt
    min_points: int = 2
    min_size_mm: float = 0.0
    max_size_mm: float = 450.0          # breiter = Körper / Rücken, kein Touch
    edge_margin: float = 0.03           # Rand um die Projektionsfläche (Anteil der Fläche)
    # Verfolgung
    max_jump_mm: float = 350.0          # weitester Sprung zwischen zwei Scans
    min_hits: int = 1                   # Scans bis "berührt" (1 = sofort, nötig für Bälle)
    max_missed: int = 1                 # so viele Scans darf ein Objekt fehlen
    smooth_mm: float = 60.0             # Bewegungen unter diesem Wert werden geglättet
    smooth_min: float = 0.35

    @classmethod
    def from_dict(cls, d: dict) -> "TrackerConfig":
        known = {k: v for k, v in (d or {}).items() if k in cls.__dataclass_fields__}
        return cls(**known)


class Background:
    """Entfernung des leeren Raums je Winkel (0,25°-Schritte).

    Alles, was deutlich näher ist als dieser Wert, ist ein neues Objekt. So verschwinden
    Boden, Seitenwände, Rahmen, Kabel und Stellen, an denen der Strahl die Wand streift.
    """

    N_BINS = 1440

    def __init__(self) -> None:
        self.dist = np.full(self.N_BINS, np.inf, dtype=np.float32)
        self.learned = False
        self.version = 0
        self._acc: list[np.ndarray] | None = None
        self._want = 0

    @property
    def learning(self) -> bool:
        return self._acc is not None

    @property
    def progress(self) -> float:
        return len(self._acc) / self._want if self._acc is not None else 1.0

    def start_learning(self, n_scans: int = 30) -> None:
        self._acc, self._want = [], n_scans

    def clear(self) -> None:
        self.dist[:] = np.inf
        self.learned = False
        self._acc = None
        self.version += 1

    @classmethod
    def bins_of(cls, ang_deg: np.ndarray) -> np.ndarray:
        return (ang_deg * (cls.N_BINS / 360.0)).astype(np.int32) % cls.N_BINS

    def add(self, scan: Scan) -> None:
        ok = scan.dist > 0
        row = np.full(self.N_BINS, np.inf, dtype=np.float32)
        np.minimum.at(row, self.bins_of(scan.angles[ok]), scan.dist[ok])
        self._acc.append(row)
        if len(self._acc) >= self._want:
            self._finish()

    def _finish(self) -> None:
        stack = np.stack(self._acc)
        seen = np.isfinite(stack)
        count = seen.sum(axis=0)
        # 10. Perzentil: bei flatternden Kanten zählt die nähere Fläche, ein einzelner
        # Ausreißer macht den Winkel aber nicht blind.
        filled = np.where(seen, stack, np.nan)
        with warnings.catch_warnings():     # Winkel ganz ohne Messung: nan, kein Fehler
            warnings.simplefilter("ignore", RuntimeWarning)
            low = np.nanpercentile(filled, 10, axis=0)
        self.dist = np.where(count >= max(2, 0.3 * len(stack)), low, np.inf).astype(np.float32)
        self.learned = True
        self._acc = None
        self.version += 1

    def threshold(self, cfg: TrackerConfig) -> np.ndarray:
        d = self.dist
        for s in range(1, cfg.bg_dilate_bins + 1):
            d = np.minimum(d, np.minimum(np.roll(self.dist, s), np.roll(self.dist, -s)))
        return d * (1.0 - cfg.bg_margin_rel) - cfg.bg_margin_mm

    def save(self, path) -> None:
        np.save(path, self.dist)

    def load(self, path) -> bool:
        try:
            d = np.load(path)
        except (OSError, ValueError):
            return False
        if d.shape != (self.N_BINS,):
            return False
        self.dist = d.astype(np.float32)
        self.learned = True
        self.version += 1
        return True


@dataclass
class Cluster:
    x: float            # Sensor-Koordinaten, mm
    y: float
    size: float         # Ausdehnung, mm
    n: int              # Anzahl Messpunkte


@dataclass
class Track:
    id: int
    x: float
    y: float
    u: float = float("nan")     # Wand-Koordinaten 0…1 (nan ohne Kalibrierung)
    v: float = float("nan")
    size: float = 0.0
    hits: int = 1
    missed: int = 0
    active: bool = False        # "down" wurde gemeldet
    t0: float = 0.0


@dataclass
class Event:
    kind: str           # "down" | "move" | "up"
    id: int
    u: float
    v: float
    x: float
    y: float


@dataclass
class FrameResult:
    scan: Scan
    x: np.ndarray
    y: np.ndarray
    valid: np.ndarray
    fg: np.ndarray
    clusters: list = field(default_factory=list)
    tracks: list = field(default_factory=list)
    events: list = field(default_factory=list)
    proc_ms: float = 0.0


class Tracker:
    def __init__(self, cfg: TrackerConfig | None = None):
        self.cfg = cfg or TrackerConfig()
        self.background = Background()
        self.h: np.ndarray | None = None       # Sensor → Wand, None = unkalibriert
        self.tracks: list[Track] = []
        self._next_id = 1
        self._thr: np.ndarray | None = None
        self._thr_key = None

    def set_homography(self, h) -> None:
        self.h = None if h is None else np.asarray(h, dtype=np.float64)
        self.tracks = []

    def _threshold(self) -> np.ndarray:
        c = self.cfg
        key = (self.background.version, c.bg_margin_mm, c.bg_margin_rel, c.bg_dilate_bins)
        if key != self._thr_key:
            self._thr, self._thr_key = self.background.threshold(c), key
        return self._thr

    def to_wall(self, x: float, y: float):
        if self.h is None:
            return float("nan"), float("nan")
        u, v, _ = apply_h(self.h, x, y)
        return float(u), float(v)

    # ── ein Scan ──
    def process(self, scan: Scan) -> FrameResult:
        t_start = time.perf_counter()
        cfg = self.cfg
        d = scan.dist
        x, y = polar_to_xy(scan.angles, d)
        valid = (d >= cfg.min_range_mm) & (d <= cfg.max_range_mm) & (scan.inten >= cfg.min_intensity)
        res = FrameResult(scan, x, y, valid, np.zeros(len(d), dtype=bool))

        if self.background.learning:
            self.background.add(scan)
            res.events = self._release_all()
            return res

        if self.h is None and not self.background.learned:
            # Weder Hintergrund noch Fläche bekannt: der ganze Raum wäre "Vordergrund".
            res.events = self._release_all()
            return res

        fg = valid & (d < self._threshold()[Background.bins_of(scan.angles)])
        if self.h is not None:
            u, v, w = apply_h(self.h, x, y)
            m = cfg.edge_margin
            with np.errstate(invalid="ignore"):
                fg &= (w > 0) & (u >= -m) & (u <= 1 + m) & (v >= -m) & (v <= 1 + m)
        res.fg = fg
        res.clusters = self._cluster(x[fg], y[fg])
        res.events = self._track(res.clusters, scan.t)
        res.tracks = [Track(**t.__dict__) for t in self.tracks]
        res.proc_ms = (time.perf_counter() - t_start) * 1000.0
        return res

    def _cluster(self, px: np.ndarray, py: np.ndarray) -> list[Cluster]:
        cfg = self.cfg
        n = len(px)
        if n == 0:
            return []
        gaps = np.hypot(np.diff(px), np.diff(py))
        breaks = np.nonzero(gaps > cfg.cluster_gap_mm)[0] + 1
        groups = np.split(np.arange(n), breaks)
        # Objekt genau an der Nahtstelle des Umlaufs: Anfang und Ende gehören zusammen.
        if len(groups) > 1 and np.hypot(px[0] - px[-1], py[0] - py[-1]) <= cfg.cluster_gap_mm:
            groups[0] = np.concatenate([groups.pop(), groups[0]])
        out = []
        for g in groups:
            if len(g) < cfg.min_points:
                continue
            gx, gy = px[g], py[g]
            size = float(np.hypot(np.ptp(gx), np.ptp(gy)))
            if size < cfg.min_size_mm or size > cfg.max_size_mm:
                continue
            out.append(Cluster(float(gx.mean()), float(gy.mean()), size, len(g)))
        return out

    def _event(self, kind: str, t: Track) -> Event:
        return Event(kind, t.id, t.u, t.v, t.x, t.y)

    def _release_all(self) -> list[Event]:
        events = [self._event("up", t) for t in self.tracks if t.active]
        self.tracks = []
        return events

    def _track(self, clusters: list[Cluster], now: float) -> list[Event]:
        cfg = self.cfg
        events: list[Event] = []
        tracks = self.tracks
        used_t: set[int] = set()
        used_c: set[int] = set()

        if tracks and clusters:
            pairs = []
            for i, t in enumerate(tracks):
                for j, c in enumerate(clusters):
                    dist = float(np.hypot(t.x - c.x, t.y - c.y))
                    if dist <= cfg.max_jump_mm:
                        pairs.append((dist, i, j))
            for dist, i, j in sorted(pairs):
                if i in used_t or j in used_c:
                    continue
                used_t.add(i)
                used_c.add(j)
                t, c = tracks[i], clusters[j]
                # Ruhende Hand: stark glätten (Messrauschen). Schnelle Bewegung: direkt folgen.
                a = min(1.0, max(cfg.smooth_min, dist / max(cfg.smooth_mm, 1e-6)))
                t.x += a * (c.x - t.x)
                t.y += a * (c.y - t.y)
                t.u, t.v = self.to_wall(t.x, t.y)
                t.size = c.size
                t.hits += 1
                t.missed = 0
                if t.active:
                    events.append(self._event("move", t))
                elif t.hits >= cfg.min_hits:
                    t.active = True
                    events.append(self._event("down", t))

        survivors = []
        for i, t in enumerate(tracks):
            if i not in used_t:
                t.missed += 1
                if t.missed > cfg.max_missed:
                    if t.active:
                        events.append(self._event("up", t))
                    continue
            survivors.append(t)

        for j, c in enumerate(clusters):
            if j in used_c:
                continue
            u, v = self.to_wall(c.x, c.y)
            t = Track(self._next_id, c.x, c.y, u, v, c.size, t0=now)
            self._next_id += 1
            if cfg.min_hits <= 1:
                t.active = True
                events.append(self._event("down", t))
            survivors.append(t)

        self.tracks = survivors
        return events
