"""LDROBOT-Messpakete (LD06 / LD19 / STL-27L) lesen und schreiben.

Ein Paket ist 47 Byte lang:

    0      Header 0x54
    1      VerLen 0x2C   (Pakettyp 1, 12 Messpunkte)
    2-3    Drehzahl in Grad/s            (uint16, little endian)
    4-5    Startwinkel in 0,01°          (uint16)
    6-41   12 × [Distanz in mm (uint16), Intensität (uint8)]
    42-43  Endwinkel in 0,01°            (uint16)
    44-45  Zeitstempel in ms, 0…29999    (uint16)
    46     CRC-8 über die Bytes 0…45     (Polynom 0x4D, Startwert 0)

Die Winkel der 12 Punkte liegen gleichmäßig zwischen Start- und Endwinkel.
"""
from __future__ import annotations

import struct

import numpy as np

HEADER = 0x54
VERLEN = 0x2C
FRAME_LEN = 47
POINTS_PER_FRAME = 12

# Kopf, den die ESP32-Bridge vor jedes UDP-Datagramm setzt.
BRIDGE_MAGIC = b"LDB1"
BRIDGE_HEADER_LEN = 8


def _make_crc_table(poly: int = 0x4D) -> bytes:
    table = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ poly) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        table.append(c)
    return bytes(table)


CRC_TABLE = _make_crc_table()
_CRC_NP = np.frombuffer(CRC_TABLE, dtype=np.uint8)


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c = CRC_TABLE[c ^ b]
    return c


FRAME_DTYPE = np.dtype(
    [
        ("header", "u1"),
        ("verlen", "u1"),
        ("speed", "<u2"),
        ("start", "<u2"),
        ("points", [("dist", "<u2"), ("inten", "u1")], (POINTS_PER_FRAME,)),
        ("end", "<u2"),
        ("ts", "<u2"),
        ("crc", "u1"),
    ]
)
assert FRAME_DTYPE.itemsize == FRAME_LEN

_EMPTY = np.zeros(0, dtype=FRAME_DTYPE)


def build_frame(speed_dps: int, start_cdeg: int, dists, intens, end_cdeg: int, ts_ms: int) -> bytes:
    """Ein gültiges Paket erzeugen (für Simulator und Tests)."""
    body = bytearray(struct.pack("<BBHH", HEADER, VERLEN, speed_dps & 0xFFFF, start_cdeg % 36000))
    for d, i in zip(dists, intens):
        body += struct.pack("<HB", int(d) & 0xFFFF, int(i) & 0xFF)
    body += struct.pack("<HH", end_cdeg % 36000, ts_ms % 30000)
    body.append(crc8(body))
    return bytes(body)


class FrameParser:
    """Findet gültige Pakete in einem Bytestrom.

    Kommt ein Block, der genau aus ganzen, gültigen Paketen besteht (der Normalfall bei
    der Bridge), wird er in einem Rutsch geprüft. Alles andere – abgeschnittene Pakete,
    Datenmüll, ein roher UART-Mitschnitt – läuft über die langsamere Suche Byte für Byte.
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self.frames_ok = 0
        self.crc_errors = 0
        self.skipped_bytes = 0

    def feed(self, data: bytes) -> np.ndarray:
        if not self._buf and data and len(data) % FRAME_LEN == 0:
            frames = self._parse_aligned(data)
            if frames is not None:
                self.frames_ok += len(frames)
                return frames
        self._buf += data
        return self._parse_stream()

    @staticmethod
    def _parse_aligned(data: bytes):
        raw = np.frombuffer(data, dtype=np.uint8).reshape(-1, FRAME_LEN)
        if not (np.all(raw[:, 0] == HEADER) and np.all(raw[:, 1] == VERLEN)):
            return None
        crc = np.zeros(len(raw), dtype=np.uint8)
        for col in range(FRAME_LEN - 1):
            crc = _CRC_NP[crc ^ raw[:, col]]
        if not np.array_equal(crc, raw[:, FRAME_LEN - 1]):
            return None
        return np.frombuffer(data, dtype=FRAME_DTYPE)

    def _parse_stream(self) -> np.ndarray:
        buf = self._buf
        n = len(buf)
        pos = 0
        good = []
        while n - pos >= FRAME_LEN:
            if buf[pos] != HEADER:
                nxt = buf.find(HEADER, pos + 1)
                if nxt < 0:
                    nxt = n
                self.skipped_bytes += nxt - pos
                pos = nxt
                continue
            if buf[pos + 1] == VERLEN:
                frame = bytes(buf[pos : pos + FRAME_LEN])
                if crc8(frame[:-1]) == frame[-1]:
                    good.append(frame)
                    pos += FRAME_LEN
                    continue
                self.crc_errors += 1
            self.skipped_bytes += 1
            pos += 1
        del buf[:pos]
        if not good:
            return _EMPTY
        self.frames_ok += len(good)
        return np.frombuffer(b"".join(good), dtype=FRAME_DTYPE)


def frames_to_points(frames: np.ndarray):
    """Pakete → (Winkel in Grad, Distanz in mm, Intensität), jeweils 12 Werte pro Paket.

    Pakete mit unplausibler Winkelspanne (mehr als 20° für 12 Punkte) werden verworfen.
    """
    start = frames["start"].astype(np.float32) / 100.0
    end = frames["end"].astype(np.float32) / 100.0
    span = (end - start) % 360.0
    ok = span < 20.0
    if not np.all(ok):
        frames, start, span = frames[ok], start[ok], span[ok]
    step = span / (POINTS_PER_FRAME - 1)
    idx = np.arange(POINTS_PER_FRAME, dtype=np.float32)
    ang = (start[:, None] + step[:, None] * idx[None, :]) % 360.0
    dist = frames["points"]["dist"].astype(np.float32)
    inten = frames["points"]["inten"]
    return ang.ravel(), dist.ravel(), np.ascontiguousarray(inten).ravel()
