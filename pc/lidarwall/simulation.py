"""Simulierter LiDAR an einer Wand – zum Ausprobieren und Testen ohne Hardware.

Wand-Koordinaten in mm: x von links (0) nach rechts (Breite), y von oben (0) nach unten
(Höhe). Der Sensor sitzt oben mittig knapp über der Projektionsfläche. Der Raum drum
herum (Boden, Decke, Seitenwände) ist ein Rechteck. Hände und Bälle sind Kreise.

Der Simulator liefert dieselben 47-Byte-Pakete und denselben Datagramm-Kopf wie die
ESP32-Bridge, mit 21.600 Punkten/s und 10 Umdrehungen/s wie der STL-27L. Jeder Messpunkt
hat seinen eigenen Zeitpunkt: ein Ball, der nur 30 ms in der Scan-Ebene ist, wird – wie
in echt – nur gesehen, wenn der Strahl in dieser Zeit gerade vorbeikommt.
"""
from __future__ import annotations

import struct

import numpy as np

from .protocol import BRIDGE_MAGIC, POINTS_PER_FRAME, build_frame


class Scene:
    def __init__(self, width=5000.0, height=3000.0, sensor_above=60.0, mount_rot_deg=143.0,
                 mirrored=False, noise_mm=8.0, seed=1):
        self.width, self.height = width, height
        self.sensor = (width / 2.0, -sensor_above)
        self.mount_rot_deg = mount_rot_deg      # wohin die 0°-Richtung des Sensors zeigt (0 = nach oben)
        self.mirrored = mirrored                # Sensor "von hinten" montiert
        self.noise_mm = noise_mm
        self.room = (-300.0, -350.0, width + 300.0, height + 40.0)     # links, oben, rechts, unten
        self.timed: list[tuple] = []            # (x, y, radius, t0, t1)
        self.live: list[tuple] = []             # (x, y, radius) – gilt, solange es in der Liste steht
        self._rng = np.random.default_rng(seed)

    def add(self, x, y, radius, t0, t1) -> None:
        self.timed.append((float(x), float(y), float(radius), float(t0), float(t1)))

    def add_uv(self, u, v, radius, t0, t1) -> None:
        self.add(u * self.width, v * self.height, radius, t0, t1)

    def measure(self, theta_deg: np.ndarray, t: np.ndarray) -> np.ndarray:
        """Distanz in mm für jeden Strahl (Sensorwinkel, Zeitpunkt)."""
        phi = np.radians(self.mount_rot_deg + (-theta_deg if self.mirrored else theta_deg))
        dx, dy = np.sin(phi), -np.cos(phi)
        sx, sy = self.sensor
        left, top, right, bottom = self.room
        with np.errstate(divide="ignore", invalid="ignore"):
            tx = np.where(dx > 0, (right - sx) / dx, np.where(dx < 0, (left - sx) / dx, np.inf))
            ty = np.where(dy > 0, (bottom - sy) / dy, np.where(dy < 0, (top - sy) / dy, np.inf))
        dist = np.minimum(tx, ty)

        objects = [(x, y, r, -np.inf, np.inf) for x, y, r in list(self.live)] + self.timed
        for ox, oy, r, t0, t1 in objects:
            cx, cy = ox - sx, oy - sy
            along = cx * dx + cy * dy
            perp2 = cx * cx + cy * cy - along * along
            hit = (along > 0) & (perp2 < r * r) & (t >= t0) & (t < t1)
            if np.any(hit):
                d_hit = along - np.sqrt(np.maximum(r * r - perp2, 0.0))
                dist = np.where(hit & (d_hit < dist), d_hit, dist)

        dist = dist + self._rng.normal(0.0, self.noise_mm, size=dist.shape)
        return np.where((dist > 20.0) & (dist < 25000.0), dist, 0.0)


class LidarSim:
    POINTS_PER_REV = 2160
    HZ = 10.0
    POINT_RATE = POINTS_PER_REV * HZ        # 21.600 Punkte/s

    def __init__(self, scene: Scene):
        self.scene = scene
        self.k = 0          # laufende Nummer des nächsten Messpunkts
        self.seq = 0

    @property
    def time(self) -> float:
        return self.k / self.POINT_RATE

    def frames(self, n_frames: int) -> bytes:
        n = n_frames * POINTS_PER_FRAME
        k = self.k + np.arange(n)
        theta = (k % self.POINTS_PER_REV) * (360.0 / self.POINTS_PER_REV)
        t = k / self.POINT_RATE
        dist = self.scene.measure(theta, t)
        out = bytearray()
        for f in range(n_frames):
            s = slice(f * POINTS_PER_FRAME, (f + 1) * POINTS_PER_FRAME)
            out += build_frame(
                int(360 * self.HZ),
                int(round(theta[s][0] * 100)),
                dist[s],
                np.where(dist[s] > 0, 200, 0),
                int(round(theta[s][-1] * 100)),
                int(t[s][0] * 1000),
            )
        self.k += n
        return bytes(out)

    def datagram(self, n_frames: int = 24) -> bytes:
        payload = self.frames(n_frames)
        head = BRIDGE_MAGIC + struct.pack("<HBB", self.seq & 0xFFFF, n_frames, 0)
        self.seq += 1
        return head + payload
