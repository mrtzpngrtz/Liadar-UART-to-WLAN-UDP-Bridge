"""Tests ohne Hardware: Protokoll, Zusammensetzen der Umläufe, Kalibrierung, Tracking, Ausgaben.

    python tests/test_pipeline.py        (aus dem Ordner pc/)
    oder: pytest tests/
"""
from __future__ import annotations

import socket
import struct
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from lidarwall.config import Config  # noqa: E402
from lidarwall.geometry import apply_h, fit_homography  # noqa: E402
from lidarwall.outputs import ContactManager, OutputHub, osc_bundle, osc_message  # noqa: E402
from lidarwall.pipeline import Pipeline  # noqa: E402
from lidarwall.protocol import FRAME_LEN, FrameParser, build_frame, crc8, frames_to_points  # noqa: E402
from lidarwall.receiver import LidarReceiver, ScanAssembler  # noqa: E402
from lidarwall.simulation import LidarSim, Scene  # noqa: E402

# Beispielpaket aus dem LDROBOT-Entwicklerhandbuch (LD06/LD19, gleiches Format wie STL-27L).
REFERENCE_FRAME = bytes.fromhex(
    "54 2C 68 08 AB 7E E0 00 E4 DC 00 E2 D9 00 E5 D5 00 E3 D3 00 E4 D0 00 E9 CD 00 E4 CA 00 E2 "
    "C7 00 E9 C5 00 E5 C2 00 E5 C0 00 E5 BE 82 3A 1A 50"
)


class Recorder:
    """Ausgabe, die nur mitschreibt."""

    label = "Test"

    def __init__(self):
        self.log = []

    def start(self):
        return ""

    def down(self, cid, u, v):
        self.log.append(("down", cid, u, v))

    def move(self, cid, u, v):
        self.log.append(("move", cid, u, v))

    def up(self, cid):
        self.log.append(("up", cid))

    def commit(self):
        pass

    def tick(self, t):
        pass

    def release_all(self):
        pass


class Rig:
    """Simulator und Pipeline direkt gekoppelt (ohne Netzwerk, ohne Echtzeit)."""

    def __init__(self, **scene_args):
        self.dir = tempfile.TemporaryDirectory()
        cfg = Config(Path(self.dir.name) / "test.json")
        cfg["bridge_host"] = ""
        self.scene = Scene(**scene_args)
        self.sim = LidarSim(self.scene)
        self.pipe = Pipeline(cfg)
        self.rec = Recorder()
        self.pipe.hub.add("rec", self.rec, enabled=True)
        self.parser = FrameParser()
        self.asm = ScanAssembler()
        self.cut_seen = None

    def step(self) -> None:
        if self.pipe.receiver._pending_cut is not None:       # was sonst der Empfangs-Thread tut
            self.asm.set_cut(self.pipe.receiver._pending_cut)
            self.cut_seen = self.pipe.receiver._pending_cut
            self.pipe.receiver._pending_cut = None
        frames = self.parser.feed(self.sim.datagram()[8:])
        ang, dist, inten = frames_to_points(frames)
        for scan in self.asm.push(ang, dist, inten, 10.0, self.sim.time):
            self.pipe.on_scan(scan)
        self.pipe.tick(self.sim.time)

    def run(self, seconds: float) -> None:
        end = self.sim.time + seconds
        while self.sim.time < end:
            self.step()

    def run_until(self, cond, limit: float = 30.0) -> None:
        end = self.sim.time + limit
        while not cond():
            assert self.sim.time < end, "Zeitüberschreitung im Test"
            self.step()

    def calibrate(self, radius: float = 40.0):
        pipe, scene = self.pipe, self.scene
        pipe.learn_background()
        self.run_until(lambda: pipe.tracker.background.learned and not pipe.tracker.background.learning)
        pipe.start_calibration()
        t = self.sim.time + 0.6
        for u, v in pipe.cfg["calibration"]["targets"]:
            scene.add_uv(u, v, radius, t, t + 1.3)
            t += 2.0
        self.run_until(lambda: pipe.calib.done)
        size = pipe.finish_calibration()
        self.run(1.0)
        self.rec.log.clear()
        return size


# ───────────────────────── Protokoll ─────────────────────────
def test_crc_reference_frame():
    assert len(REFERENCE_FRAME) == FRAME_LEN
    assert crc8(REFERENCE_FRAME[:-1]) == REFERENCE_FRAME[-1] == 0x50
    frames = FrameParser().feed(REFERENCE_FRAME)
    assert len(frames) == 1
    f = frames[0]
    assert int(f["speed"]) == 2152 and int(f["start"]) == 32427 and int(f["end"]) == 33470
    assert int(f["points"]["dist"][0]) == 224 and int(f["points"]["inten"][0]) == 228
    ang, dist, inten = frames_to_points(frames)
    assert abs(ang[0] - 324.27) < 1e-3 and abs(ang[-1] - 334.70) < 1e-3 and len(ang) == 12


def test_parser_resyncs_on_garbage_and_split_input():
    good = [build_frame(3600, i * 200, range(100, 112), [200] * 12, i * 200 + 183, i) for i in range(40)]
    bad = bytearray(good[5])
    bad[20] ^= 0xFF
    stream = b"\x00\x54\x2c\x99" + b"".join(good[:5]) + bytes(bad) + b"\x54" + b"".join(good[5:])
    p = FrameParser()
    got = 0
    for i in range(0, len(stream), 61):         # absichtlich quer zu den Paketgrenzen zerschnitten
        got += len(p.feed(stream[i : i + 61]))
    assert got == 40, got
    assert p.crc_errors >= 1 and p.skipped_bytes >= 4 + FRAME_LEN + 1

    p2 = FrameParser()                          # der schnelle Weg für saubere Datagramme
    assert len(p2.feed(b"".join(good))) == 40 and p2.crc_errors == 0


def test_assembler_builds_full_revolutions():
    sim = LidarSim(Scene())
    asm, parser = ScanAssembler(cut_deg=77.0), FrameParser()
    scans = []
    for _ in range(40):
        ang, dist, inten = frames_to_points(parser.feed(sim.frames(24)))
        scans += asm.push(ang, dist, inten, 10.0, sim.time)
    assert len(scans) >= 4
    for s in scans:
        assert len(s.angles) == 2160, len(s.angles)
        rel = (s.angles - 77.0) % 360.0
        assert np.all(np.diff(rel) > 0), "Umlauf muss am Schnittwinkel beginnen und aufsteigen"


def test_homography_exact_for_four_points():
    src = [(100, 200), (4100, 150), (4300, 2900), (-50, 3100)]
    dst = [(0.1, 0.2), (0.9, 0.2), (0.9, 0.9), (0.1, 0.9)]
    h = fit_homography(src, dst)
    u, v, _ = apply_h(h, [p[0] for p in src], [p[1] for p in src])
    assert np.allclose(u, [d[0] for d in dst], atol=1e-9) and np.allclose(v, [d[1] for d in dst], atol=1e-9)


# ───────────────────────── Gesamtablauf ─────────────────────────
def _touch_error(rig: Rig, points, radius=40.0):
    """Berührt nacheinander `points` (u, v) und gibt die Abweichungen in mm zurück."""
    errs = []
    for u, v in points:
        rig.rec.log.clear()
        t = rig.sim.time + 0.1
        rig.scene.add_uv(u, v, radius, t, t + 0.6)
        rig.run(1.2)
        downs = [e for e in rig.rec.log if e[0] == "down"]
        ups = [e for e in rig.rec.log if e[0] == "up"]
        assert len(downs) == 1 and len(ups) == 1, (u, v, rig.rec.log)
        last = [e for e in rig.rec.log if e[0] in ("down", "move")][-1]
        errs.append(np.hypot((last[2] - u) * rig.scene.width, (last[3] - v) * rig.scene.height))
    return errs


def test_calibration_and_touch_accuracy():
    grid = [(0.05, 0.05), (0.5, 0.1), (0.95, 0.05), (0.25, 0.5), (0.75, 0.5), (0.05, 0.95), (0.5, 0.95), (0.95, 0.95)]
    for mount_rot, mirrored in ((143.0, False), (20.0, True), (265.0, False)):
        rig = Rig(mount_rot_deg=mount_rot, mirrored=mirrored)
        width, height = rig.calibrate()
        # Die Schätzung fällt etwas zu klein aus: gemessen wird die dem Sensor zugewandte
        # Seite der Hand, nicht ihre Mitte.
        assert abs(width - 5000) < 120 and abs(height - 3000) < 120, (width, height)
        assert rig.cut_seen is not None, "nach der Kalibrierung muss der Schnittwinkel gesetzt sein"
        errs = _touch_error(rig, grid)
        print(f"   Montage {mount_rot:5.1f}°{' gespiegelt' if mirrored else ''}: Fläche {width:.0f} × {height:.0f} mm, "
              f"Fehler Mittel {np.mean(errs):.0f} mm, max {np.max(errs):.0f} mm")
        assert max(errs) < 60, errs


def test_swipe_is_one_continuous_contact():
    rig = Rig()
    rig.calibrate()
    t0 = rig.sim.time + 0.2
    for i in range(60):                         # 1,5 s Wischen von links nach rechts, 2 m/s
        rig.scene.add(1000 + i * 50, 1500, 40, t0 + i * 0.025, t0 + (i + 1) * 0.025)
    rig.run(2.5)
    kinds = [e[0] for e in rig.rec.log]
    assert kinds.count("down") == 1 and kinds.count("up") == 1, kinds
    us = [e[2] for e in rig.rec.log if e[0] in ("down", "move")]
    assert len(us) >= 12 and us == sorted(us) and us[-1] - us[0] > 0.5, us


def test_two_hands_are_two_contacts():
    rig = Rig()
    rig.calibrate()
    t0 = rig.sim.time + 0.2
    rig.scene.add_uv(0.3, 0.6, 40, t0, t0 + 0.8)
    rig.scene.add_uv(0.7, 0.4, 40, t0, t0 + 0.8)
    rig.run(1.5)
    ids = {e[1] for e in rig.rec.log if e[0] == "down"}
    assert len(ids) == 2, rig.rec.log


def test_static_object_disappears_after_background_learning():
    rig = Rig()
    rig.calibrate()
    rig.scene.live.append((2500.0, 2000.0, 60.0))      # etwas bleibt an der Wand kleben
    rig.run(0.6)
    assert any(e[0] == "down" for e in rig.rec.log)
    rig.pipe.learn_background()
    rig.run_until(lambda: not rig.pipe.tracker.background.learning)
    rig.run(0.3)
    rig.rec.log.clear()
    rig.run(1.0)
    assert not rig.rec.log, rig.rec.log
    # … und davor wird trotzdem noch berührt (dahinter liegt es im Schatten)
    errs = _touch_error(rig, [(0.2, 0.3)])
    assert errs[0] < 60


def test_hit_mode_taps_once_and_honours_cooldown():
    rig = Rig()
    rig.calibrate()
    rig.pipe.set_mode("hit")
    t0 = rig.sim.time + 0.2
    rig.scene.add_uv(0.5, 0.5, 60, t0, t0 + 0.25)                # Treffer
    rig.scene.add(2500, 1750, 60, t0 + 0.45, t0 + 0.7)           # derselbe Ball rutscht 25 cm tiefer nochmal durch
    rig.scene.add_uv(0.2, 0.3, 60, t0 + 0.45, t0 + 0.7)          # zweiter Ball woanders: zählt
    rig.run(2.0)
    downs = [e for e in rig.rec.log if e[0] == "down"]
    ups = [e for e in rig.rec.log if e[0] == "up"]
    assert len(downs) == 2 and len(ups) == 2, rig.rec.log
    assert not any(e[0] == "move" for e in rig.rec.log)
    assert abs(downs[0][2] - 0.5) < 0.03 and abs(downs[1][2] - 0.2) < 0.03


def test_cooldown_unit():
    hub = OutputHub()
    rec = Recorder()
    hub.add("rec", rec, enabled=True)
    cm = ContactManager(hub, "hit", tap_ms=80, cooldown_ms=400, cooldown_radius_mm=300)

    class E:
        def __init__(self, i, x, y, kind="down"):
            self.kind, self.id, self.u, self.v, self.x, self.y = kind, i, 0.5, 0.5, x, y

    cm.handle([E(1, 0, 0)], 0.00)
    cm.handle([E(2, 100, 0)], 0.20)             # zu nah, zu früh
    cm.handle([E(3, 900, 0)], 0.20)             # weit genug weg
    cm.tick(0.30)
    cm.handle([E(3, 900, 0, "move")], 0.50)     # Objekt 3 liegt weiter an der Wand …
    cm.handle([E(3, 900, 0, "up")], 0.80)       # … und verschwindet erst jetzt
    cm.handle([E(4, 50, 0)], 0.80)              # bei Objekt 1 ist die Sperre abgelaufen
    cm.handle([E(5, 950, 0)], 1.00)             # bei Objekt 3 läuft sie noch (0,2 s nach dem Verschwinden)
    cm.handle([E(6, 950, 0)], 1.50)             # jetzt nicht mehr
    cm.tick(2.0)
    assert [e[1] for e in rec.log if e[0] == "down"] == [1, 3, 4, 6]
    assert [e[1] for e in rec.log if e[0] == "up"] == [1, 3, 4, 6]


# ───────────────────────── Netzwerk und Ausgaben ─────────────────────────
def test_udp_receiver_and_subscription():
    port = 19876
    sim = LidarSim(Scene())
    scans = []
    fake_bridge = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fake_bridge.bind(("127.0.0.1", 0))
    fake_bridge.settimeout(3.0)
    rx = LidarReceiver(port, f"127.0.0.1:{fake_bridge.getsockname()[1]}", scans.append)
    rx.start()
    try:
        msg, addr = fake_bridge.recvfrom(64)        # der Empfänger meldet sich von selbst an
        assert msg == b"LDSUB" and addr[1] == port
        fake_bridge.sendto(b"LDBRIDGE1 name=sim ip=127.0.0.1 rssi=-48 fps=1800", addr)
        for i in range(120):
            d = sim.datagram()
            if i != 50:                             # ein Datagramm geht "verloren"
                fake_bridge.sendto(d, addr)
            time.sleep(0.001)
        deadline = time.time() + 3.0
        while len(scans) < 10 and time.time() < deadline:
            time.sleep(0.02)
    finally:
        rx.stop()
        rx.join(2.0)
        fake_bridge.close()
    assert len(scans) >= 10, len(scans)
    assert rx.stats.lost == 1 and rx.stats.bridge_info.get("rssi") == "-48", rx.stats
    assert rx.parser.crc_errors == 0


def _parse_osc_bundle(data: bytes):
    assert data[:8] == b"#bundle\0"
    pos, msgs = 16, []
    while pos < len(data):
        (n,) = struct.unpack_from(">i", data, pos)
        m = data[pos + 4 : pos + 4 + n]
        pos += 4 + n
        a_end = m.index(b"\0")
        t_start = (a_end + 4) & ~3
        t_end = m.index(b"\0", t_start)
        tags = m[t_start + 1 : t_end].decode()
        p = (t_end + 4) & ~3
        args = []
        for tag in tags:
            if tag == "s":
                e = m.index(b"\0", p)
                args.append(m[p:e].decode())
                p = (e + 4) & ~3
            else:
                args.append(struct.unpack_from(">i" if tag == "i" else ">f", m, p)[0])
                p += 4
        msgs.append((m[:a_end].decode(), args))
    return msgs


def test_tuio_output_end_to_end():
    assert osc_message("/a", 1, 0.5, "x") == b"/a\0\0,ifs\0\0\0\0" + struct.pack(">if", 1, 0.5) + b"x\0\0\0"
    assert _parse_osc_bundle(osc_bundle([osc_message("/tuio/2Dcur", "fseq", 7)])) == [("/tuio/2Dcur", ["fseq", 7])]

    listener = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    listener.bind(("127.0.0.1", 0))
    listener.settimeout(0.01)
    rig = Rig()
    rig.pipe.hub.outputs["tuio"].addr = listener.getsockname()
    rig.pipe.set_output("tuio", True)
    rig.calibrate()
    t0 = rig.sim.time + 0.2
    rig.scene.add_uv(0.25, 0.75, 40, t0, t0 + 0.5)
    rig.run(1.5)
    sets, alive_counts = [], []
    while True:
        try:
            data = listener.recv(4096)
        except socket.timeout:
            break
        for addr, args in _parse_osc_bundle(data):
            assert addr == "/tuio/2Dcur"
            if args[0] == "set":
                sets.append(args)
            elif args[0] == "alive":
                alive_counts.append(len(args) - 1)
    listener.close()
    assert sets and abs(sets[-1][2] - 0.25) < 0.02 and abs(sets[-1][3] - 0.75) < 0.02, sets
    assert 1 in alive_counts and alive_counts[-1] == 0, alive_counts


def test_windows_struct_sizes():
    if sys.platform != "win32":
        return
    import ctypes

    from lidarwall.outputs import MouseOutput, WinTouchOutput, list_monitors

    rect = lambda: None  # noqa: E731
    is64 = ctypes.sizeof(ctypes.c_void_p) == 8
    assert ctypes.sizeof(MouseOutput(rect)._INPUT) == (40 if is64 else 28)
    assert ctypes.sizeof(WinTouchOutput(rect)._INFO) == (144 if is64 else 136)
    mons = list_monitors()
    assert mons and mons[0].primary and mons[0].w > 0


# ───────────────────────── Bälle: wie oft sieht ein 10-Hz-Scanner einen Wurf? ─────────────────────────
def measure_ball_detection(dwell_ms: float, n: int = 300, radius: float = 50.0) -> float:
    rig = Rig()
    rig.calibrate()
    rig.pipe.set_mode("hit")
    rng = np.random.default_rng(7)
    hits = 0
    for _ in range(n):
        rig.rec.log.clear()
        t0 = rig.sim.time + 0.05 + rng.uniform(0, 0.1)
        rig.scene.timed.clear()
        rig.scene.add_uv(rng.uniform(0.1, 0.9), rng.uniform(0.1, 0.9), radius, t0, t0 + dwell_ms / 1000.0)
        rig.run(0.7)
        hits += any(e[0] == "down" for e in rig.rec.log)
    return hits / n


if __name__ == "__main__":
    tests = [(k, v) for k, v in list(globals().items()) if k.startswith("test_") and callable(v)]
    failed = 0
    for name, fn in tests:
        t = time.perf_counter()
        try:
            fn()
            print(f"ok    {name}  ({(time.perf_counter() - t) * 1000:.0f} ms)")
        except Exception:
            failed += 1
            import traceback

            print(f"FEHLER {name}")
            traceback.print_exc()
    if "--balls" in sys.argv:
        print("\nErkennungsrate für Bälle (Ø 10 cm) je nach Verweildauer in der Scan-Ebene:")
        for ms in (15, 30, 60, 100, 150):
            print(f"   {ms:4d} ms  →  {measure_ball_detection(ms) * 100:3.0f} %")
    print(f"\n{len(tests) - failed} von {len(tests)} Tests bestanden")
    sys.exit(1 if failed else 0)
