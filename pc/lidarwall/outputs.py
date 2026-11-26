"""Ausgaben für erkannte Kontakte: Maus, Windows-Touch (Multitouch) und TUIO.

Alle Ausgaben haben dieselbe kleine Schnittstelle:

    down(id, u, v) · move(id, u, v) · up(id)     Kontakt beginnt / bewegt sich / endet
    commit()                                     ein zusammengehöriger Satz Änderungen ist fertig
    tick(t)                                      regelmäßig aufrufen (Lebenszeichen)
    release_all()                                alles loslassen

(u, v) sind Wand-Koordinaten 0…1, (0, 0) = oben links.
"""
from __future__ import annotations

import ctypes
import math
import socket
import struct
import sys
import time
from collections import deque
from dataclasses import dataclass

IS_WIN = sys.platform == "win32"

if IS_WIN:
    from ctypes import wintypes

    _user32 = ctypes.WinDLL("user32", use_last_error=True)


# ───────────────────────── Monitore ─────────────────────────
@dataclass
class Monitor:
    x: int
    y: int
    w: int
    h: int
    primary: bool = False

    def __str__(self) -> str:
        return f"{self.w}×{self.h} bei ({self.x}, {self.y})" + (" · Hauptanzeige" if self.primary else "")


def enable_dpi_awareness() -> None:
    """Ohne das rechnet Windows bei skalierten Anzeigen (125 %, 150 %) mit falschen Pixeln."""
    if not IS_WIN:
        return
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(2)
    except (AttributeError, OSError):
        try:
            _user32.SetProcessDPIAware()
        except (AttributeError, OSError):
            pass


def list_monitors() -> list[Monitor]:
    """Alle Anzeigen in Pixeln des virtuellen Desktops; Hauptanzeige zuerst, dann von links nach rechts."""
    mons: list[Monitor] = []
    if IS_WIN:

        class MONITORINFO(ctypes.Structure):
            _fields_ = [
                ("cbSize", wintypes.DWORD),
                ("rcMonitor", wintypes.RECT),
                ("rcWork", wintypes.RECT),
                ("dwFlags", wintypes.DWORD),
            ]

        proc_t = ctypes.WINFUNCTYPE(
            wintypes.BOOL, wintypes.HMONITOR, wintypes.HDC, ctypes.POINTER(wintypes.RECT), wintypes.LPARAM
        )
        _user32.GetMonitorInfoW.argtypes = [wintypes.HMONITOR, ctypes.POINTER(MONITORINFO)]
        _user32.EnumDisplayMonitors.argtypes = [wintypes.HDC, ctypes.c_void_p, proc_t, wintypes.LPARAM]

        def on_monitor(hmon, _hdc, _rect, _lparam):
            info = MONITORINFO()
            info.cbSize = ctypes.sizeof(MONITORINFO)
            if _user32.GetMonitorInfoW(hmon, ctypes.byref(info)):
                r = info.rcMonitor
                mons.append(Monitor(r.left, r.top, r.right - r.left, r.bottom - r.top, bool(info.dwFlags & 1)))
            return True

        _user32.EnumDisplayMonitors(None, None, proc_t(on_monitor), 0)
    else:
        try:
            from screeninfo import get_monitors

            mons = [Monitor(m.x, m.y, m.width, m.height, bool(m.is_primary)) for m in get_monitors()]
        except Exception:
            mons = []
    mons.sort(key=lambda m: (not m.primary, m.x, m.y))
    return mons


def _clamp01(a: float) -> float:
    return 0.0 if a < 0.0 else 1.0 if a > 1.0 else a


# ───────────────────────── Maus ─────────────────────────
class MouseOutput:
    """Der erste Kontakt steuert den Mauszeiger und hält die linke Taste gedrückt."""

    label = "Maus"

    MOVE, LEFTDOWN, LEFTUP, VIRTUALDESK, ABSOLUTE = 0x0001, 0x0002, 0x0004, 0x4000, 0x8000

    def __init__(self, get_rect):
        self.get_rect = get_rect
        self.primary = None
        self.error = ""
        self._pos = (0.0, 0.0)
        self._pynput = None
        if IS_WIN:

            class MOUSEINPUT(ctypes.Structure):
                _fields_ = [
                    ("dx", wintypes.LONG),
                    ("dy", wintypes.LONG),
                    ("mouseData", wintypes.DWORD),
                    ("dwFlags", wintypes.DWORD),
                    ("time", wintypes.DWORD),
                    ("dwExtraInfo", ctypes.c_size_t),
                ]

            class INPUT(ctypes.Structure):
                _fields_ = [("type", wintypes.DWORD), ("mi", MOUSEINPUT)]

            self._INPUT = INPUT
        else:
            try:
                from pynput.mouse import Button, Controller

                self._pynput = (Controller(), Button.left)
            except Exception:
                self.error = "Mausausgabe braucht unter macOS/Linux das Paket pynput"

    def start(self) -> str:
        return self.error

    def _send(self, u: float, v: float, flags: int) -> None:
        r = self.get_rect()
        px = r.x + _clamp01(u) * (r.w - 1)
        py = r.y + _clamp01(v) * (r.h - 1)
        if IS_WIN:
            gm = _user32.GetSystemMetrics
            vx, vy, vw, vh = gm(76), gm(77), gm(78), gm(79)     # virtueller Desktop
            inp = self._INPUT()
            inp.type = 0
            inp.mi.dx = int(round((px - vx) * 65535 / max(vw - 1, 1)))
            inp.mi.dy = int(round((py - vy) * 65535 / max(vh - 1, 1)))
            inp.mi.dwFlags = flags | self.MOVE | self.ABSOLUTE | self.VIRTUALDESK
            _user32.SendInput(1, ctypes.byref(inp), ctypes.sizeof(inp))
        elif self._pynput:
            ctl, left = self._pynput
            ctl.position = (px, py)
            if flags & self.LEFTDOWN:
                ctl.press(left)
            if flags & self.LEFTUP:
                ctl.release(left)

    def down(self, cid, u, v) -> None:
        if self.primary is None:
            self.primary = cid
            self._pos = (u, v)
            self._send(u, v, 0)                 # erst hinfahren, dann drücken
            self._send(u, v, self.LEFTDOWN)

    def move(self, cid, u, v) -> None:
        if cid == self.primary:
            self._pos = (u, v)
            self._send(u, v, 0)

    def up(self, cid) -> None:
        if cid == self.primary:
            self._send(*self._pos, self.LEFTUP)
            self.primary = None

    def commit(self) -> None:
        pass

    def tick(self, t: float) -> None:
        pass

    def release_all(self) -> None:
        if self.primary is not None:
            self.up(self.primary)


# ───────────────────────── Windows-Touch ─────────────────────────
class WinTouchOutput:
    """Echte Touch-Eingaben für Windows (bis zu 10 Finger) über InjectTouchInput.

    Programme sehen sie wie einen Touchscreen: Browser, Unity, TouchDesigner, Windows selbst.
    Fenster, die als Administrator laufen, nehmen sie nur an, wenn dieses Programm
    ebenfalls als Administrator läuft.
    """

    label = "Windows-Touch"
    MAX_CONTACTS = 10
    PT_TOUCH = 2
    F_INRANGE, F_INCONTACT, F_DOWN, F_UPDATE, F_UP = 0x0002, 0x0004, 0x00010000, 0x00020000, 0x00040000
    MASK_CONTACTAREA, MASK_ORIENTATION, MASK_PRESSURE = 0x1, 0x2, 0x4
    KEEPALIVE_S = 0.05

    def __init__(self, get_rect):
        self.get_rect = get_rect
        self.error = ""
        self._ready = False
        self._contacts: dict = {}       # id → [slot, x, y, zustand]
        self._last_inject = 0.0
        if not IS_WIN:
            self.error = "Windows-Touch gibt es nur unter Windows"
            return

        class POINTER_INFO(ctypes.Structure):
            _fields_ = [
                ("pointerType", ctypes.c_uint32),
                ("pointerId", ctypes.c_uint32),
                ("frameId", ctypes.c_uint32),
                ("pointerFlags", ctypes.c_uint32),
                ("sourceDevice", wintypes.HANDLE),
                ("hwndTarget", wintypes.HWND),
                ("ptPixelLocation", wintypes.POINT),
                ("ptHimetricLocation", wintypes.POINT),
                ("ptPixelLocationRaw", wintypes.POINT),
                ("ptHimetricLocationRaw", wintypes.POINT),
                ("dwTime", wintypes.DWORD),
                ("historyCount", ctypes.c_uint32),
                ("InputData", ctypes.c_int32),
                ("dwKeyStates", wintypes.DWORD),
                ("PerformanceCount", ctypes.c_uint64),
                ("ButtonChangeType", ctypes.c_int),
            ]

        class POINTER_TOUCH_INFO(ctypes.Structure):
            _fields_ = [
                ("pointerInfo", POINTER_INFO),
                ("touchFlags", ctypes.c_uint32),
                ("touchMask", ctypes.c_uint32),
                ("rcContact", wintypes.RECT),
                ("rcContactRaw", wintypes.RECT),
                ("orientation", ctypes.c_uint32),
                ("pressure", ctypes.c_uint32),
            ]

        self._INFO = POINTER_TOUCH_INFO

    def start(self) -> str:
        if self.error or self._ready:
            return self.error
        if not _user32.InitializeTouchInjection(self.MAX_CONTACTS, 1):   # 1 = normale Touch-Rückmeldung
            self.error = f"InitializeTouchInjection fehlgeschlagen (Fehler {ctypes.get_last_error()})"
        else:
            self._ready = True
        return self.error

    def _pixel(self, u: float, v: float):
        r = self.get_rect()
        return int(round(r.x + _clamp01(u) * (r.w - 1))), int(round(r.y + _clamp01(v) * (r.h - 1)))

    def down(self, cid, u, v) -> None:
        if not self._ready or cid in self._contacts or len(self._contacts) >= self.MAX_CONTACTS:
            return
        used = {c[0] for c in self._contacts.values()}
        slot = next(i for i in range(self.MAX_CONTACTS) if i not in used)
        self._contacts[cid] = [slot, *self._pixel(u, v), "down"]

    def move(self, cid, u, v) -> None:
        c = self._contacts.get(cid)
        if c and c[3] != "up":
            c[1], c[2] = self._pixel(u, v)

    def up(self, cid) -> None:
        c = self._contacts.get(cid)
        if not c:
            return
        if c[3] == "down":          # Windows hat das Aufsetzen noch nicht gesehen: erst melden
            self.commit()
        c[3] = "up"

    def commit(self) -> None:
        if not self._ready or not self._contacts:
            return
        arr = (self._INFO * len(self._contacts))()
        for info, (slot, x, y, state) in zip(arr, self._contacts.values()):
            p = info.pointerInfo
            p.pointerType = self.PT_TOUCH
            p.pointerId = slot
            p.ptPixelLocation.x, p.ptPixelLocation.y = x, y
            if state == "down":
                p.pointerFlags = self.F_DOWN | self.F_INRANGE | self.F_INCONTACT
            elif state == "up":
                p.pointerFlags = self.F_UP
            else:
                p.pointerFlags = self.F_UPDATE | self.F_INRANGE | self.F_INCONTACT
            info.touchMask = self.MASK_CONTACTAREA | self.MASK_ORIENTATION | self.MASK_PRESSURE
            info.orientation = 90
            info.pressure = 32000
            info.rcContact.left, info.rcContact.right = x - 4, x + 4
            info.rcContact.top, info.rcContact.bottom = y - 4, y + 4
        ok = _user32.InjectTouchInput(len(arr), arr)
        self._last_inject = time.perf_counter()
        if not ok:
            self.error = f"InjectTouchInput fehlgeschlagen (Fehler {ctypes.get_last_error()})"
            self._contacts.clear()      # Zustand verwerfen, der nächste Kontakt fängt neu an
            return
        self.error = ""
        for cid in [k for k, c in self._contacts.items() if c[3] == "up"]:
            del self._contacts[cid]
        for c in self._contacts.values():
            c[3] = "hold"

    def tick(self, t: float) -> None:
        # Windows beendet einen Kontakt von selbst, wenn er nicht laufend bestätigt wird.
        if self._contacts and t - self._last_inject >= self.KEEPALIVE_S:
            self.commit()

    def release_all(self) -> None:
        for c in self._contacts.values():
            if c[3] == "down":
                self.commit()
                break
        for c in self._contacts.values():
            c[3] = "up"
        self.commit()


# ───────────────────────── TUIO ─────────────────────────
def _osc_string(s: str) -> bytes:
    b = s.encode("ascii") + b"\0"
    return b + b"\0" * (-len(b) % 4)


def osc_message(address: str, *args) -> bytes:
    tags, payload = ",", b""
    for a in args:
        if isinstance(a, str):
            tags += "s"
            payload += _osc_string(a)
        elif isinstance(a, float):
            tags += "f"
            payload += struct.pack(">f", a)
        else:
            tags += "i"
            payload += struct.pack(">i", int(a))
    return _osc_string(address) + _osc_string(tags) + payload


def osc_bundle(messages) -> bytes:
    out = b"#bundle\0" + struct.pack(">Q", 1)      # Zeitmarke 1 = sofort
    for m in messages:
        out += struct.pack(">i", len(m)) + m
    return out


class TuioOutput:
    """TUIO 1.1 (/tuio/2Dcur) per UDP – für TouchDesigner, Unity, Processing, openFrameworks …"""

    label = "TUIO"
    IDLE_S = 0.5

    def __init__(self, host: str = "127.0.0.1", port: int = 3333, source: str = "lidarwall"):
        self.addr = (host, port)
        self.source = source
        self.error = ""
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._cursors: dict = {}        # id → [u, v, vu, vv, t]
        self._fseq = 0
        self._last_send = 0.0
        self._dirty = False

    def start(self) -> str:
        return ""

    @staticmethod
    def _sid(cid) -> int:
        return int(cid) & 0x7FFFFFFF

    def down(self, cid, u, v) -> None:
        self._cursors[cid] = [_clamp01(u), _clamp01(v), 0.0, 0.0, None]
        self._dirty = True

    def move(self, cid, u, v) -> None:
        c = self._cursors.get(cid)
        if c:
            c[2], c[3] = _clamp01(u) - c[0], _clamp01(v) - c[1]      # wird in commit() zu Geschwindigkeit
            c[0], c[1] = _clamp01(u), _clamp01(v)
            self._dirty = True

    def up(self, cid) -> None:
        if self._cursors.pop(cid, None) is not None:
            self._dirty = True

    def _send(self, t: float) -> None:
        self._fseq += 1
        msgs = [
            osc_message("/tuio/2Dcur", "source", self.source),
            osc_message("/tuio/2Dcur", "alive", *[self._sid(c) for c in self._cursors]),
        ]
        for cid, c in self._cursors.items():
            dt = t - c[4] if c[4] else 0.0
            vu, vv = (c[2] / dt, c[3] / dt) if dt > 1e-3 else (0.0, 0.0)
            msgs.append(osc_message("/tuio/2Dcur", "set", self._sid(cid), float(c[0]), float(c[1]), float(vu), float(vv), 0.0))
            c[2], c[3], c[4] = 0.0, 0.0, t
        msgs.append(osc_message("/tuio/2Dcur", "fseq", self._fseq))
        try:
            self._sock.sendto(osc_bundle(msgs), self.addr)
            self.error = ""
        except OSError as e:
            self.error = str(e)
        self._last_send = t
        self._dirty = False

    def commit(self) -> None:
        if self._dirty:
                self._send(time.perf_counter())

    def tick(self, t: float) -> None:
        # TUIO-Empfänger erwarten regelmäßig die Liste der lebenden Kontakte, auch wenn sie leer ist.
        if t - self._last_send >= (0.1 if self._cursors else self.IDLE_S):
            self._send(t)

    def release_all(self) -> None:
        if self._cursors:
            self._cursors.clear()
            self._dirty = True
            self.commit()


# ───────────────────────── Verteiler ─────────────────────────
class OutputHub:
    """Reicht Kontakte an alle eingeschalteten Ausgaben weiter."""

    def __init__(self):
        self.outputs: dict = {}
        self.enabled: dict = {}
        self.paused = False         # Not-Aus (Strg+Alt+P)
        self.suppressed = False     # während Kalibrierung und Testbild

    def add(self, name: str, output, enabled: bool = False) -> None:
        self.outputs[name] = output
        self.enabled[name] = False
        if enabled:
            self.set_enabled(name, True)

    def set_enabled(self, name: str, on: bool) -> str:
        out = self.outputs[name]
        if on:
            err = out.start()
            if err:
                return err
        else:
            out.release_all()
        self.enabled[name] = on
        return ""

    def set_paused(self, paused: bool) -> None:
        if paused:
            self.release_all()
        self.paused = paused

    def set_suppressed(self, suppressed: bool) -> None:
        if suppressed:
            self.release_all()
        self.suppressed = suppressed

    def _active(self):
        if self.paused or self.suppressed:
            return ()
        return [o for n, o in self.outputs.items() if self.enabled[n]]

    def down(self, cid, u, v):
        for o in self._active():
            o.down(cid, u, v)

    def move(self, cid, u, v):
        for o in self._active():
            o.move(cid, u, v)

    def up(self, cid):
        for o in self._active():
            o.up(cid)

    def commit(self):
        for o in self._active():
            o.commit()

    def tick(self, t: float):
        for o in self._active():
            o.tick(t)

    def release_all(self):
        for n, o in self.outputs.items():
            if self.enabled[n]:
                o.release_all()


# ───────────────────────── Touch- und Hit-Modus ─────────────────────────
class ContactManager:
    """Macht aus den Ereignissen des Trackers Kontakte für die Ausgaben.

    touch:  ein Objekt an der Wand ist ein gedrückter Finger – drücken, ziehen, loslassen.
    hit:    jedes neu auftauchende Objekt ist ein kurzer Tipp (für Bälle). Taucht in der
            Nähe einer Stelle, an der eben noch etwas war, gleich wieder etwas auf – der
            Ball prallt ab oder rutscht an der Wand herunter –, wird das ignoriert. Der
            Cooldown zählt ab dem Moment, in dem das erste Objekt zuletzt gesehen wurde.
    """

    def __init__(self, hub: OutputHub, mode="touch", tap_ms=80.0, cooldown_ms=400.0, cooldown_radius_mm=300.0):
        self.hub = hub
        self.mode = mode
        self.tap_s = tap_ms / 1000.0
        self.cooldown_s = cooldown_ms / 1000.0
        self.cooldown_radius = cooldown_radius_mm
        self.contacts: dict = {}                    # id → (u, v), für die Anzeige
        self.recent_hits: deque = deque(maxlen=32)  # (t, u, v), für die Anzeige
        self._taps: dict = {}                       # id → Zeitpunkt zum Loslassen
        self._seen: dict = {}                       # id → (zuletzt gesehen, x, y) für den Cooldown

    def set_mode(self, mode: str) -> None:
        self.release_all()
        self.mode = mode

    def release_all(self) -> None:
        for cid in list(self.contacts):
            self.hub.up(cid)
        self.hub.commit()
        self.contacts.clear()
        self._taps.clear()
        self._seen.clear()

    def handle(self, events, t: float) -> None:
        if self._seen:
            self._seen = {i: s for i, s in self._seen.items() if t - s[0] <= self.cooldown_s}
        for e in events:
            if not (math.isfinite(e.u) and math.isfinite(e.v)):
                continue                            # noch nicht kalibriert
            u, v = _clamp01(e.u), _clamp01(e.v)
            if self.mode == "hit":
                others = [s for i, s in self._seen.items() if i != e.id]
                self._seen[e.id] = (t, e.x, e.y)    # jedes Lebenszeichen verlängert die Sperre
                if e.kind != "down":
                    continue
                if any(math.hypot(e.x - sx, e.y - sy) < self.cooldown_radius for _, sx, sy in others):
                    continue
                self.recent_hits.append((t, u, v))
                self.contacts[e.id] = (u, v)
                self._taps[e.id] = t + self.tap_s
                self.hub.down(e.id, u, v)
            elif e.kind == "down":
                self.recent_hits.append((t, u, v))
                self.contacts[e.id] = (u, v)
                self.hub.down(e.id, u, v)
            elif e.id in self.contacts:
                if e.kind == "move":
                    self.contacts[e.id] = (u, v)
                    self.hub.move(e.id, u, v)
                else:
                    del self.contacts[e.id]
                    self.hub.up(e.id)
        self.hub.commit()

    def tick(self, t: float) -> None:
        due = [cid for cid, when in self._taps.items() if t >= when]
        for cid in due:
            del self._taps[cid]
            if self.contacts.pop(cid, None) is not None:
                self.hub.up(cid)
        if due:
            self.hub.commit()
        self.hub.tick(t)
