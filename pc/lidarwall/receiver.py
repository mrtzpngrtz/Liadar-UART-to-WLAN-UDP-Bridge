"""UDP-Empfang: Datagramme der Bridge → Pakete → vollständige Umläufe (Scans)."""
from __future__ import annotations

import socket
import threading
import time
from dataclasses import dataclass, field

import numpy as np

from .protocol import BRIDGE_HEADER_LEN, BRIDGE_MAGIC, FrameParser, frames_to_points


@dataclass
class Scan:
    angles: np.ndarray      # Grad, im Uhrzeigersinn, in Messreihenfolge
    dist: np.ndarray        # mm, 0 = keine Messung
    inten: np.ndarray       # 0…255
    t: float                # time.perf_counter() beim Eintreffen des letzten Punkts
    hz: float               # Umläufe pro Sekunde laut Sensor


class ScanAssembler:
    """Setzt den Punktstrom zu Umläufen zusammen. Ein Umlauf endet am Winkel `cut_deg`."""

    def __init__(self, cut_deg: float = 0.0, max_points: int = 8000):
        self.cut = cut_deg % 360.0
        self.max_points = max_points
        self._parts: list[tuple[np.ndarray, np.ndarray, np.ndarray]] = []
        self._count = 0
        self._last_rel: float | None = None
        self._synced = False

    def set_cut(self, cut_deg: float) -> None:
        self.cut = cut_deg % 360.0
        self._parts, self._count = [], 0
        self._last_rel, self._synced = None, False

    def _append(self, ang, dist, inten) -> None:
        if len(ang):
            self._parts.append((ang, dist, inten))
            self._count += len(ang)

    def _emit(self, t: float, hz: float):
        parts, self._parts, self._count = self._parts, [], 0
        if not self._synced:            # der erste Umlauf nach dem Start ist unvollständig
            self._synced = True
            return None
        if not parts:
            return None
        return Scan(
            np.concatenate([p[0] for p in parts]),
            np.concatenate([p[1] for p in parts]),
            np.concatenate([p[2] for p in parts]),
            t,
            hz,
        )

    def push(self, ang, dist, inten, hz: float, t: float) -> list[Scan]:
        if len(ang) == 0:
            return []
        rel = (ang - self.cut) % 360.0
        first = rel[0] if self._last_rel is None else self._last_rel
        prev = np.concatenate(([first], rel[:-1]))
        wraps = np.nonzero(rel < prev - 180.0)[0]
        self._last_rel = float(rel[-1])
        scans = []
        start = 0
        for w in wraps:
            self._append(ang[start:w], dist[start:w], inten[start:w])
            scan = self._emit(t, hz)
            if scan is not None:
                scans.append(scan)
            start = int(w)
        self._append(ang[start:], dist[start:], inten[start:])
        if self._count > self.max_points:      # Sensor dreht nicht (mehr): nichts ansammeln
            self._parts, self._count, self._synced = [], 0, False
        return scans


@dataclass
class ReceiverStats:
    datagrams: int = 0
    lost: int = 0
    bytes: int = 0
    scans: int = 0
    last_rx: float = 0.0
    bridge_addr: tuple | None = None
    bridge_info: dict = field(default_factory=dict)
    error: str = ""


class LidarReceiver(threading.Thread):
    """Empfängt im Hintergrund und ruft `on_scan(scan)` für jeden vollständigen Umlauf auf.

    Die Bridge sendet nur an angemeldete Empfänger. Deshalb schickt dieser Thread einmal
    pro Sekunde "LDSUB" an `bridge_host` (Name oder IP, optional mit :Port) und an jede
    Adresse, von der schon Daten gekommen sind.
    """

    def __init__(self, port: int = 9876, bridge_host: str = "", on_scan=None, cut_deg: float = 0.0):
        super().__init__(daemon=True, name="lidar-rx")
        self.port = port
        self.bridge_host = bridge_host
        self.on_scan = on_scan
        self.parser = FrameParser()
        self.assembler = ScanAssembler(cut_deg)
        self.stats = ReceiverStats()
        self._halt = threading.Event()
        self._sock: socket.socket | None = None
        self._resolved: tuple | None = None
        self._expect_seq: int | None = None
        self._lock = threading.Lock()
        self._pending_cut: float | None = None

    def set_cut(self, cut_deg: float) -> None:
        with self._lock:
            self._pending_cut = cut_deg

    def stop(self) -> None:
        self._halt.set()

    # ── Adresse der Bridge auflösen (eigener Thread: mDNS kann Sekunden dauern) ──
    def _resolve_loop(self) -> None:
        host, port = self.bridge_host, self.port
        if ":" in host:
            host, _, p = host.rpartition(":")
            port = int(p)
        while not self._halt.is_set():
            try:
                info = socket.getaddrinfo(host, port, socket.AF_INET, socket.SOCK_DGRAM)
                self._resolved = info[0][4]
                wait = 30.0
            except OSError:
                wait = 3.0
            self._halt.wait(wait)

    def _subscribe(self, msg: bytes = b"LDSUB") -> None:
        addrs = {a for a in (self._resolved, self.stats.bridge_addr) if a}
        for addr in addrs:
            try:
                self._sock.sendto(msg, addr)
            except OSError:
                pass

    def run(self) -> None:
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
            sock.bind(("", self.port))
            sock.settimeout(0.2)
        except OSError as e:
            self.stats.error = f"UDP-Port {self.port} lässt sich nicht öffnen: {e}"
            return
        self._sock = sock
        if self.bridge_host:
            threading.Thread(target=self._resolve_loop, daemon=True, name="lidar-resolve").start()

        last_sub = 0.0
        while not self._halt.is_set():
            now = time.perf_counter()
            if now - last_sub >= 1.0:
                last_sub = now
                self._subscribe()
            try:
                data, addr = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                # Windows meldet hier u. a. "Port nicht erreichbar" für zuvor gesendete Pakete.
                continue
            self._handle(data, addr, time.perf_counter())
        self._subscribe(b"LDBYE")
        sock.close()

    def _handle(self, data: bytes, addr, t: float) -> None:
        st = self.stats
        if data.startswith(b"LDBRIDGE"):
            st.bridge_addr = addr
            st.bridge_info = dict(p.split("=", 1) for p in data.decode("ascii", "replace").split()[1:] if "=" in p)
            return
        if data[:4] == BRIDGE_MAGIC and len(data) >= BRIDGE_HEADER_LEN:
            seq = data[4] | (data[5] << 8)
            if self._expect_seq is not None:
                gap = (seq - self._expect_seq) & 0xFFFF
                if 0 < gap < 2000:
                    st.lost += gap
            self._expect_seq = (seq + 1) & 0xFFFF
            payload = data[BRIDGE_HEADER_LEN:]
        else:
            payload = data          # roher LiDAR-Strom ohne Bridge-Kopf
        st.bridge_addr = addr
        st.datagrams += 1
        st.bytes += len(data)
        st.last_rx = t

        frames = self.parser.feed(payload)
        if len(frames) == 0:
            return
        with self._lock:
            if self._pending_cut is not None:
                self.assembler.set_cut(self._pending_cut)
                self._pending_cut = None
        ang, dist, inten = frames_to_points(frames)
        hz = float(np.median(frames["speed"])) / 360.0
        for scan in self.assembler.push(ang, dist, inten, hz, t):
            st.scans += 1
            if self.on_scan:
                self.on_scan(scan)
