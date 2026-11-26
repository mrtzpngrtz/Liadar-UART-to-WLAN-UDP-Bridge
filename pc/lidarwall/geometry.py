"""Koordinaten und Kalibrierung.

Sensor-Koordinaten: Millimeter in der Scan-Ebene, Ursprung = Drehachse des Sensors.
Der Sensor zählt Winkel im Uhrzeigersinn ab seiner 0°-Richtung; hier zeigt 0° nach
"oben" (−y), x nach rechts, y nach unten – so sieht ein Plot aus wie der Blick auf
den Sensor von oben.

Wand-Koordinaten (u, v): 0…1 über die Projektionsfläche, (0, 0) = oben links.
Die Abbildung Sensor → Wand ist eine Homographie. Sie deckt Drehung, Spiegelung,
Maßstab, Versatz und eine trapezförmig verzerrte Projektion in einem Schritt ab.
"""
from __future__ import annotations

import numpy as np


def polar_to_xy(ang_deg, dist):
    a = np.radians(ang_deg)
    return dist * np.sin(a), -dist * np.cos(a)


def xy_to_angle(x, y):
    return np.degrees(np.arctan2(x, -np.asarray(y))) % 360.0


def fit_homography(src, dst) -> np.ndarray:
    """Homographie H mit dst ≈ H·src aus mindestens 4 Punktpaaren (normalisierte DLT)."""
    src = np.asarray(src, dtype=np.float64)
    dst = np.asarray(dst, dtype=np.float64)
    if len(src) < 4 or len(src) != len(dst):
        raise ValueError("mindestens 4 Punktpaare nötig")

    def normalize(p):
        c = p.mean(axis=0)
        s = np.sqrt(2.0) / max(float(np.mean(np.linalg.norm(p - c, axis=1))), 1e-12)
        t = np.array([[s, 0, -s * c[0]], [0, s, -s * c[1]], [0, 0, 1]])
        return (p - c) * s, t

    a, ta = normalize(src)
    b, tb = normalize(dst)
    rows = []
    for (x, y), (u, v) in zip(a, b):
        rows.append([-x, -y, -1, 0, 0, 0, u * x, u * y, u])
        rows.append([0, 0, 0, -x, -y, -1, v * x, v * y, v])
    _, _, vt = np.linalg.svd(np.asarray(rows))
    h = np.linalg.inv(tb) @ vt[-1].reshape(3, 3) @ ta
    if abs(h[2, 2]) < 1e-12:
        raise ValueError("Kalibrierpunkte sind entartet")
    return h / h[2, 2]


def apply_h(h: np.ndarray, x, y):
    """(x, y) → (u, v, w). Punkte mit w ≤ 0 liegen hinter dem Horizont der Abbildung."""
    x = np.asarray(x, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    w = h[2, 0] * x + h[2, 1] * y + h[2, 2]
    ws = np.where(np.abs(w) < 1e-12, np.nan, w)
    u = (h[0, 0] * x + h[0, 1] * y + h[0, 2]) / ws
    v = (h[1, 0] * x + h[1, 1] * y + h[1, 2]) / ws
    return u, v, w


def region_outline(h: np.ndarray, n_per_edge: int = 16) -> np.ndarray:
    """Rand der Projektionsfläche in Sensor-Koordinaten (geschlossener Linienzug)."""
    t = np.linspace(0.0, 1.0, n_per_edge, endpoint=False)
    u = np.concatenate([t, np.ones_like(t), 1 - t, np.zeros_like(t)])
    v = np.concatenate([np.zeros_like(t), t, np.ones_like(t), 1 - t])
    x, y, _ = apply_h(np.linalg.inv(h), u, v)
    return np.stack([x, y], axis=1)


def scan_cut_angle(h: np.ndarray) -> float:
    """Sensorwinkel, an dem ein Umlauf "endet".

    Der Strahl überstreicht die Projektionsfläche nur in einem Teil der Umdrehung. Wird
    der Umlauf direkt hinter diesem Teil abgeschlossen, kann ein Treffer sofort
    ausgewertet werden, statt bis zum Ende der vollen Umdrehung zu warten.
    """
    pts = region_outline(h, 32)
    ang = np.sort(xy_to_angle(pts[:, 0], pts[:, 1]))
    gaps = np.diff(np.concatenate([ang, [ang[0] + 360.0]]))
    i = int(np.argmax(gaps))
    if gaps[i] < 10.0:      # Sensor sitzt mitten in der Fläche: kein freier Sektor
        return 0.0
    return float((ang[i] + min(5.0, gaps[i] / 2)) % 360.0)


def view_orientation(h: np.ndarray):
    """Drehung (Grad) und Spiegelung, mit denen die Sensoransicht die Wand aufrecht zeigt."""
    hinv = np.linalg.inv(h)
    cx, cy, _ = apply_h(hinv, 0.5, 0.5)
    rx, ry, _ = apply_h(hinv, 1.0, 0.5)
    bx, by, _ = apply_h(hinv, 0.5, 1.0)
    right = np.array([rx - cx, ry - cy])
    down = np.array([bx - cx, by - cy])
    flip = bool(right[0] * down[1] - right[1] * down[0] < 0)
    if flip:
        right = right * np.array([-1.0, 1.0])
    rot = -np.degrees(np.arctan2(right[1], right[0]))
    return float(rot), flip


class CalibrationSession:
    """Führt durch die Kalibrierung: nacheinander jedes Ziel berühren und kurz halten.

    Pro Scan wird update() mit den Mittelpunkten aller erkannten Objekte aufgerufen.
    Ein Punkt gilt als erfasst, wenn genau ein Objekt `hold_scans` Scans lang ruhig bleibt.
    """

    def __init__(self, targets, hold_scans: int = 8, stable_mm: float = 60.0, release_scans: int = 3):
        self.targets = [tuple(t) for t in targets]
        self.hold_scans = hold_scans
        self.stable_mm = stable_mm
        self.release_scans = release_scans
        self.points: list[tuple[float, float]] = []
        self.state = "release"       # release → touch → … → done
        self.hint = ""
        self._samples: list[tuple[float, float]] = []
        self._free = 0
        self._bad = 0

    @property
    def index(self) -> int:
        return len(self.points)

    @property
    def done(self) -> bool:
        return self.state == "done"

    @property
    def progress(self) -> float:
        return min(1.0, len(self._samples) / self.hold_scans)

    def undo(self) -> None:
        if self.points:
            self.points.pop()
        self._samples = []
        self._free = 0
        self.state = "release"

    def update(self, clusters) -> None:
        if self.state == "done":
            return
        n = len(clusters)
        if self.state == "release":
            self.hint = "Hand wegnehmen" if n else ""
            self._free = self._free + 1 if n == 0 else 0
            if self._free >= self.release_scans:
                self.state = "touch"
            return

        if n == 1:
            p = (float(clusters[0][0]), float(clusters[0][1]))
            if self._samples:
                mx = float(np.mean([s[0] for s in self._samples]))
                my = float(np.mean([s[1] for s in self._samples]))
                if np.hypot(p[0] - mx, p[1] - my) > self.stable_mm:
                    self._samples = []
            self._samples.append(p)
            self._bad = 0
            self.hint = "halten …"
        else:
            self._bad += 1
            self.hint = "mehrere Objekte erkannt – nur ein Ziel berühren" if n > 1 else ""
            if self._bad >= 2:       # ein einzelner Aussetzer wird verziehen
                self._samples = []

        if len(self._samples) >= self.hold_scans:
            arr = np.asarray(self._samples)
            self.points.append((float(np.median(arr[:, 0])), float(np.median(arr[:, 1]))))
            self._samples = []
            self._free = 0
            self.state = "done" if len(self.points) >= len(self.targets) else "release"

    def result(self) -> np.ndarray:
        return fit_homography(self.points, self.targets)

    def measured_size_mm(self):
        """Breite und Höhe der Projektionsfläche in mm, aus den erfassten Punkten geschätzt."""
        h = self.result()
        # Mitte links → Mitte rechts, Mitte oben → Mitte unten
        x, y, _ = apply_h(np.linalg.inv(h), [0.0, 1.0, 0.5, 0.5], [0.5, 0.5, 0.0, 1.0])
        width = float(np.hypot(x[1] - x[0], y[1] - y[0]))
        height = float(np.hypot(x[3] - x[2], y[3] - y[2]))
        return width, height
