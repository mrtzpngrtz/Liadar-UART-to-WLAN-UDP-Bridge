"""Oberfläche: Live-Ansicht, Kalibrier-Assistent und Testbild (pygame)."""
from __future__ import annotations

import argparse
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

from .config import Config
from .geometry import polar_to_xy, region_outline
from .outputs import IS_WIN, enable_dpi_awareness, list_monitors
from .pipeline import OUTPUT_NAMES, Pipeline, run_headless
from .tracker import Background

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

# Farben
BG = (14, 16, 20)
PANEL = (22, 25, 31)
GRID = (40, 45, 54)
TEXT = (220, 224, 230)
DIM = (130, 138, 150)
POINT = (86, 110, 140)
BACKDROP = (52, 58, 68)
FOREGROUND = (255, 208, 64)
REGION = (72, 200, 130)
CONTACT = (255, 96, 80)
GOOD = (72, 200, 130)
WARN = (255, 176, 64)
BAD = (255, 96, 80)

PANEL_W = 400
COUNTDOWN_S = 3.0

HELP = [
    ("C", "Kalibrieren (Vollbild auf der Projektion)"),
    ("B", "Hintergrund neu lernen (Wand frei!)"),
    ("T", "Testbild auf der Projektion"),
    ("M", "Modus Touch ↔ Hit (Bälle)"),
    ("1 2 3", "Ausgabe Maus / Windows-Touch / TUIO"),
    ("D", "Anzeige für die Projektion wechseln"),
    ("R  F", "Ansicht drehen / spiegeln"),
    ("Mausrad", "Zoom"),
    ("L", "Einstellungsdatei neu laden"),
    ("S", "Speichern"),
    ("Strg+Alt+P", "Ausgaben anhalten (überall)"),
    ("Esc", "Beenden"),
]


class App:
    def __init__(self, pipe: Pipeline, window_size=(1360, 820)):
        import pygame

        self.pg = pygame
        self.pipe = pipe
        self.cfg = pipe.cfg
        pygame.display.init()
        pygame.font.init()
        self._fonts: dict = {}
        self.win_size = window_size
        self.view = "monitor"           # monitor | calib | test
        self.running = True
        self.zoom = 1.0
        self.phase = ""                 # Kalibrierung: countdown | learning | points | result
        self.phase_t = 0.0
        self.calib_size = None
        self.calib_error = ""
        self._hotkey_down = False
        self._bg_pts = None
        self._bg_version = -1
        self._trails: dict = {}
        self.screen = None
        self._open_window(None)

    # ── Fenster ──
    def _open_window(self, monitor) -> None:
        pg = self.pg
        if self.screen is not None:
            pg.display.quit()
            pg.display.init()
        if monitor is None:
            first = self.pipe.monitors[0]
            os.environ["SDL_VIDEO_WINDOW_POS"] = f"{first.x + 60},{first.y + 60}"
            w = min(self.win_size[0], first.w - 120)
            h = min(self.win_size[1], first.h - 160)
            self.screen = pg.display.set_mode((w, h), pg.RESIZABLE)
        else:
            os.environ["SDL_VIDEO_WINDOW_POS"] = f"{monitor.x},{monitor.y}"
            self.screen = pg.display.set_mode((monitor.w, monitor.h), pg.NOFRAME)
        pg.display.set_caption("LiDAR-Wand")

    def font(self, size: int, bold: bool = False):
        key = (size, bold)
        if key not in self._fonts:
            pg = self.pg
            name = pg.font.match_font("segoeui,dejavusans,arial,helvetica", bold=bold)
            self._fonts[key] = pg.font.Font(name, size)
        return self._fonts[key]

    def text(self, s: str, pos, size=16, color=TEXT, bold=False, anchor="topleft"):
        surf = self.font(size, bold).render(s, True, color)
        rect = surf.get_rect(**{anchor: pos})
        self.screen.blit(surf, rect)
        return rect

    # ── Hauptschleife ──
    def run(self) -> None:
        pg = self.pg
        clock = pg.time.Clock()
        self.pipe.start()
        try:
            while self.running:
                self.frame()
                clock.tick(60)
        finally:
            self.pipe.stop()
            self.pipe.save()
            pg.quit()

    def frame(self) -> None:
        """Ein Durchlauf: Eingaben, Ausgaben am Leben halten, zeichnen."""
        pg = self.pg
        now = time.perf_counter()
        self.screen = pg.display.get_surface()
        for ev in pg.event.get():
            self._on_event(ev)
        if not self.running:
            return
        self._global_hotkey()
        self.pipe.tick(now)
        if self.view == "calib":
            self._calib_step(now)
        {"monitor": self._draw_monitor, "calib": self._draw_calib, "test": self._draw_test}[self.view](now)
        pg.display.flip()

    def _global_hotkey(self) -> None:
        """Strg+Alt+P hält alle Ausgaben an – auch wenn ein anderes Fenster den Fokus hat."""
        if not IS_WIN:
            return
        import ctypes

        state = ctypes.windll.user32.GetAsyncKeyState
        down = all(state(vk) & 0x8000 for vk in (0x11, 0x12, 0x50))
        if down and not self._hotkey_down:
            self._toggle_pause()
        self._hotkey_down = down

    def _toggle_pause(self) -> None:
        with self.pipe.lock:
            self.pipe.contacts.release_all()
            self.pipe.hub.set_paused(not self.pipe.hub.paused)
        self.pipe.say("Ausgaben angehalten" if self.pipe.hub.paused else "Ausgaben laufen wieder")

    def _set_view(self, view: str) -> None:
        self.view = view
        with self.pipe.lock:
            self.pipe.contacts.release_all()
            self.pipe.hub.set_suppressed(view != "monitor")
        self._trails.clear()
        self._open_window(None if view == "monitor" else self.pipe.screen_rect())

    # ── Eingaben ──
    def _on_event(self, ev) -> None:
        pg = self.pg
        if ev.type == pg.QUIT:
            self.running = False
        elif ev.type == pg.MOUSEWHEEL and self.view == "monitor":
            self.zoom = min(8.0, max(0.3, self.zoom * (1.15 ** ev.y)))
        elif ev.type == pg.KEYDOWN:
            if self.view == "monitor":
                self._key_monitor(ev)
            elif self.view == "calib":
                if ev.key == pg.K_ESCAPE:
                    self.pipe.abort_calibration()
                    self._set_view("monitor")
                elif ev.key == pg.K_BACKSPACE and self.phase == "points" and self.pipe.calib:
                    with self.pipe.lock:
                        self.pipe.calib.undo()
            elif ev.key in (pg.K_ESCAPE, pg.K_t):
                self._set_view("monitor")

    def _key_monitor(self, ev) -> None:
        pg, pipe = self.pg, self.pipe
        k = ev.key
        if k in (pg.K_ESCAPE, pg.K_q):
            self.running = False
        elif k == pg.K_c:
            self.phase, self.phase_t = "countdown", time.perf_counter()
            self.calib_error = ""
            self._set_view("calib")
        elif k == pg.K_b:
            pipe.learn_background()
            pipe.say("Hintergrund wird gelernt – Wand frei lassen")
        elif k == pg.K_t:
            self._set_view("test")
        elif k == pg.K_m:
            pipe.set_mode("hit" if self.cfg["mode"] == "touch" else "touch")
        elif k in (pg.K_1, pg.K_2, pg.K_3):
            name = OUTPUT_NAMES[k - pg.K_1]
            pipe.set_output(name, not pipe.hub.enabled[name])
        elif k == pg.K_d:
            pipe.next_monitor()
        elif k == pg.K_r:
            step = -15.0 if ev.mod & pg.KMOD_SHIFT else 15.0
            self.cfg["view"]["rot_deg"] = (self.cfg["view"]["rot_deg"] + step) % 360.0
        elif k == pg.K_f:
            self.cfg["view"]["flip"] = not self.cfg["view"]["flip"]
        elif k == pg.K_l:
            try:
                pipe.reload_tracking()
                pipe.say("Einstellungen neu geladen")
            except (OSError, ValueError, TypeError) as e:
                pipe.say(f"Einstellungsdatei fehlerhaft: {e}")
        elif k == pg.K_s:
            pipe.save()
            pipe.say(f"Gespeichert: {self.cfg.path.name}")
        elif k == pg.K_p:
            self._toggle_pause()

    # ── Kalibrier-Ablauf ──
    def _calib_step(self, now: float) -> None:
        pipe = self.pipe
        bg = pipe.tracker.background
        if self.phase == "countdown" and now - self.phase_t >= COUNTDOWN_S:
            pipe.learn_background()
            self.phase = "learning"
        elif self.phase == "learning" and not bg.learning and bg.learned:
            pipe.start_calibration()
            self.phase = "points"
        elif self.phase == "points" and pipe.calib is not None and pipe.calib.done:
            try:
                self.calib_size = pipe.finish_calibration()
                self.calib_error = ""
            except (ValueError, np.linalg.LinAlgError) as e:
                pipe.abort_calibration()
                self.calib_error = f"Kalibrierung unbrauchbar ({e}) – bitte wiederholen"
            self.phase, self.phase_t = "result", now
        elif self.phase == "result" and now - self.phase_t >= (5.0 if self.calib_error else 3.0):
            self._set_view("monitor")

    # ── Zeichnen: Hilfen ──
    def _view_transform(self, plot_w: int, plot_h: int):
        """Sensor-mm → Pixel der Live-Ansicht, als Funktion f(x, y) → (px, py)."""
        rot = math.radians(self.cfg["view"]["rot_deg"])
        flip = -1.0 if self.cfg["view"]["flip"] else 1.0
        c, s = math.cos(rot), math.sin(rot)

        def rotate(x, y):
            x = np.asarray(x, dtype=np.float64) * flip
            y = np.asarray(y, dtype=np.float64)
            return x * c - y * s, x * s + y * c

        h = self.pipe.tracker.h
        if h is not None:
            ox, oy = rotate(*region_outline(h, 8).T)
            xs, ys = np.append(ox, 0.0), np.append(oy, 0.0)      # Fläche und Sensor im Bild
            cx, cy = (xs.min() + xs.max()) / 2, (ys.min() + ys.max()) / 2
            span = max((xs.max() - xs.min()) / (plot_w * 0.86), (np.ptp(ys)) / (plot_h * 0.84), 1e-6)
            scale = self.zoom / span
        else:
            cx = cy = 0.0
            scale = self.zoom * min(plot_w, plot_h) / 2 / 5000.0

        def to_px(x, y):
            rx, ry = rotate(x, y)
            return plot_w / 2 + (rx - cx) * scale, plot_h / 2 + (ry - cy) * scale

        return to_px, scale

    def _plot(self, px, py, color, size: int, clip_w: int) -> None:
        surf = self.screen
        h = surf.get_height()
        xi = np.asarray(px).astype(np.int32)
        yi = np.asarray(py).astype(np.int32)
        ok = (xi >= 0) & (xi < clip_w - size) & (yi >= 0) & (yi < h - size)
        xi, yi = xi[ok], yi[ok]
        arr = self.pg.surfarray.pixels3d(surf)
        for dx in range(size):
            for dy in range(size):
                arr[xi + dx, yi + dy] = color
        del arr

    def _background_points(self):
        bg = self.pipe.tracker.background
        if bg.version != self._bg_version:
            self._bg_version = bg.version
            ok = np.isfinite(bg.dist)
            ang = (np.arange(Background.N_BINS)[ok] + 0.5) * (360.0 / Background.N_BINS)
            self._bg_pts = polar_to_xy(ang, bg.dist[ok]) if ok.any() else None
        return self._bg_pts

    def _status(self, now: float):
        """Zeilen für die Statusspalte: (Titel, Text, Farbe)."""
        pipe, st = self.pipe, self.pipe.receiver.stats
        rows = []
        age = now - st.last_rx if st.last_rx else None
        if st.error:
            rows.append(("Bridge", st.error, BAD))
        elif age is None or age > 1.5:
            host = self.cfg["bridge_host"] or "–"
            rows.append(("Bridge", f"keine Daten · suche {host} · UDP-Port {self.cfg['udp_port']}", BAD))
        else:
            info = st.bridge_info
            extra = f" · {info['rssi']} dBm" if info.get("rssi") not in (None, "0") else ""
            rows.append(("Bridge", f"{st.bridge_addr[0]}{extra}", GOOD))
        res = pipe.result
        if res is not None and age is not None and age <= 1.5:
            n = len(res.scan.dist)
            rate = pipe.scan_rate
            rows.append(("Scan", f"{rate:.1f} Umläufe/s · {n} Punkte · {res.proc_ms:.1f} ms Rechenzeit",
                         GOOD if rate > 8 else WARN))
            lost, crc = st.lost, pipe.receiver.parser.crc_errors
            rows.append(("Verluste", f"{lost} Datagramme · {crc} CRC-Fehler", GOOD if lost + crc == 0 else WARN))
        bg = pipe.tracker.background
        if bg.learning:
            rows.append(("Hintergrund", f"lerne … {bg.progress * 100:.0f} %", WARN))
        else:
            rows.append(("Hintergrund", "gelernt" if bg.learned else "fehlt – Taste B", GOOD if bg.learned else WARN))
        size = self.cfg["calibration"].get("size_mm")
        if pipe.tracker.h is not None:
            dims = f" · ca. {size[0] / 1000:.2f} × {size[1] / 1000:.2f} m" if size else ""
            rows.append(("Kalibrierung", f"ok{dims}", GOOD))
        else:
            rows.append(("Kalibrierung", "fehlt – Taste C", WARN))
        mon = pipe.screen_rect()
        rows.append(("Projektion", f"Anzeige {pipe.monitor_index + 1} von {len(pipe.monitors)} · {mon}", TEXT))
        rows.append(("Modus", "Touch (drücken, ziehen, loslassen)" if self.cfg["mode"] == "touch"
                     else "Hit (ein Tipp pro Treffer, mit Cooldown)", TEXT))
        return rows

    # ── Zeichnen: Live-Ansicht ──
    def _draw_monitor(self, now: float) -> None:
        pg, pipe, scr = self.pg, self.pipe, self.screen
        w, h = scr.get_size()
        plot_w = max(200, w - PANEL_W)
        scr.fill(BG)
        to_px, scale = self._view_transform(plot_w, h)
        scr.set_clip(pg.Rect(0, 0, plot_w, h))

        # Entfernungsringe um den Sensor
        sx, sy = to_px(0.0, 0.0)
        for m in range(1, 9):
            r = m * 1000.0 * scale
            if r > 3 * max(plot_w, h):
                break
            pg.draw.circle(scr, GRID, (sx, sy), r, 1)
            self.text(f"{m} m", (sx + 4, sy + r + 2), 12, DIM)
        zx, zy = to_px(0.0, -600.0)
        pg.draw.line(scr, DIM, (sx, sy), (zx, zy), 1)
        self.text("0°", (zx + 4, zy - 8), 12, DIM)
        pg.draw.circle(scr, TEXT, (sx, sy), 5)

        bgp = self._background_points()
        if bgp is not None:
            self._plot(*to_px(*bgp), BACKDROP, 2, plot_w)

        with pipe.lock:
            res = pipe.result
            contacts = dict(pipe.contacts.contacts)
        if res is not None:
            v = res.valid
            self._plot(*to_px(res.x[v], res.y[v]), POINT, 2, plot_w)
            self._plot(*to_px(res.x[res.fg], res.y[res.fg]), FOREGROUND, 3, plot_w)

        if pipe.tracker.h is not None:
            ox, oy = to_px(*region_outline(pipe.tracker.h, 8).T)
            pg.draw.lines(scr, REGION, True, list(zip(ox, oy)), 2)

        if res is not None:
            for t in res.tracks:
                tx, ty = to_px(t.x, t.y)
                live = t.id in contacts
                pg.draw.circle(scr, CONTACT if live else DIM, (tx, ty), 16, 2)
                label = f"#{t.id}"
                if math.isfinite(t.u):
                    label += f"  {t.u:.2f} / {t.v:.2f}"
                self.text(label + f"  {t.size:.0f} mm", (tx + 20, ty - 9), 13, TEXT if live else DIM)
        scr.set_clip(None)

        # Statusspalte
        pg.draw.rect(scr, PANEL, (plot_w, 0, w - plot_w, h))
        x, y = plot_w + 20, 18
        self.text("LiDAR-Wand", (x, y), 22, TEXT, bold=True)
        y += 40
        for title, body, color in self._status(now):
            self.text(title.upper(), (x, y), 11, DIM, bold=True)
            y += 15
            for line in self._wrap(body, 15, w - plot_w - 40):
                self.text(line, (x, y), 15, color)
                y += 20
            y += 6

        self.text("AUSGABEN", (x, y), 11, DIM, bold=True)
        y += 17
        for i, name in enumerate(OUTPUT_NAMES):
            out, on = pipe.hub.outputs[name], pipe.hub.enabled[name]
            label = out.label + (f" → {out.addr[0]}:{out.addr[1]}" if name == "tuio" else "")
            state = "AN" if on else "aus"
            color = (WARN if pipe.hub.paused else GOOD) if on else DIM
            self.text(f"[{i + 1}]  {label}", (x, y), 15, TEXT if on else DIM)
            self.text(state, (w - 20, y), 15, color, bold=on, anchor="topright")
            y += 20
            if on and out.error:
                for line in self._wrap(out.error, 13, w - plot_w - 40):
                    self.text(line, (x + 28, y), 13, BAD)
                    y += 17
        if pipe.hub.paused:
            y += 4
            self.text("ANGEHALTEN – Strg+Alt+P setzt fort", (x, y), 15, WARN, bold=True)
            y += 20
        y += 14

        for key, what in HELP:
            if y > h - 60:
                break
            self.text(key, (x, y), 13, TEXT, bold=True)
            self.text(what, (x + 86, y), 13, DIM)
            y += 18

        msgs = [m for m in pipe.messages if now - m[0] < 6.0]
        if msgs:
            self.text(msgs[-1][1], (16, h - 30), 15, WARN)

    def _wrap(self, s: str, size: int, width: int) -> list[str]:
        font, lines, cur = self.font(size), [], ""
        for word in s.split(" "):
            trial = f"{cur} {word}".strip()
            if cur and font.size(trial)[0] > width:
                lines.append(cur)
                cur = word
            else:
                cur = trial
        return lines + [cur] if cur else lines

    # ── Zeichnen: Kalibrierung ──
    def _target(self, pos, radius: int, color, progress: float = 0.0) -> None:
        pg, scr = self.pg, self.screen
        x, y = pos
        pg.draw.circle(scr, color, pos, radius, 3)
        pg.draw.line(scr, color, (x - radius * 1.5, y), (x + radius * 1.5, y), 2)
        pg.draw.line(scr, color, (x, y - radius * 1.5), (x, y + radius * 1.5), 2)
        if progress > 0:
            rect = pg.Rect(0, 0, radius * 3.2, radius * 3.2)
            rect.center = pos
            pg.draw.arc(scr, GOOD, rect, math.pi / 2 - progress * 2 * math.pi, math.pi / 2, 8)

    def _draw_calib(self, now: float) -> None:
        pg, pipe, scr = self.pg, self.pipe, self.screen
        w, h = scr.get_size()
        scr.fill((0, 0, 0))
        pg.draw.rect(scr, GRID, (0, 0, w, h), 3)
        targets = [(int(u * w), int(v * h)) for u, v in self.cfg["calibration"]["targets"]]
        mid = (w // 2, h // 2)
        big, small = max(28, h // 22), max(18, h // 34)
        radius = max(24, h // 24)
        data_age = now - pipe.receiver.stats.last_rx if pipe.receiver.stats.last_rx else 99.0

        if self.phase == "countdown":
            left = max(0.0, COUNTDOWN_S - (now - self.phase_t))
            self.text("Bitte die Wand frei machen", mid, big, TEXT, True, "midbottom")
            self.text(f"Der leere Hintergrund wird in {math.ceil(left)} s gelernt", (mid[0], mid[1] + 16), small, DIM, anchor="midtop")
        elif self.phase == "learning":
            self.text("Hintergrund wird gelernt …", mid, big, TEXT, True, "midbottom")
            self.text(f"{pipe.tracker.background.progress * 100:.0f} %  –  nicht in die Wand greifen",
                      (mid[0], mid[1] + 16), small, DIM, anchor="midtop")
        elif self.phase == "points":
            with pipe.lock:
                session = pipe.calib
                index, progress, hint, state = session.index, session.progress, session.hint, session.state
            for i, pos in enumerate(targets):
                if i < index:
                    self._target(pos, radius // 2, GOOD)
                elif i == index:
                    pulse = 1.0 + 0.08 * math.sin(now * 5.0)
                    self._target(pos, int(radius * pulse), TEXT if state == "touch" else DIM, progress)
                else:
                    self._target(pos, radius // 2, GRID)
            if index < len(targets):
                self.text(f"Ziel {index + 1} von {len(targets)} berühren und kurz halten", mid, big, TEXT, True, "midbottom")
                self.text(hint or "flache Hand oder Stab genau auf das Kreuz", (mid[0], mid[1] + 16), small,
                          WARN if "mehrere" in hint or "wegnehmen" in hint else DIM, anchor="midtop")
        elif self.phase == "result":
            if self.calib_error:
                self.text(self.calib_error, mid, small, BAD, True, "center")
            else:
                for pos in targets:
                    self._target(pos, radius // 2, GOOD)
                bw, bh = self.calib_size
                self.text("Kalibrierung gespeichert", mid, big, GOOD, True, "midbottom")
                self.text(f"Gemessene Projektionsfläche: ca. {bw / 1000:.2f} × {bh / 1000:.2f} m",
                          (mid[0], mid[1] + 16), small, DIM, anchor="midtop")

        if data_age > 1.5 and self.phase != "result":
            self.text("Keine Daten vom LiDAR – Bridge prüfen", (mid[0], mid[1] + 16 + small * 2), small, BAD, True, "midtop")
        self.text("Esc: abbrechen   ·   Rücktaste: letztes Ziel wiederholen", (mid[0], h - 20), max(14, h // 54), DIM, anchor="midbottom")

    # ── Zeichnen: Testbild ──
    def _draw_test(self, now: float) -> None:
        pg, pipe, scr = self.pg, self.pipe, self.screen
        w, h = scr.get_size()
        scr.fill((0, 0, 0))
        for i in range(1, 10):
            pg.draw.line(scr, GRID, (w * i // 10, 0), (w * i // 10, h), 1)
            pg.draw.line(scr, GRID, (0, h * i // 10), (w, h * i // 10), 1)
        pg.draw.rect(scr, REGION, (0, 0, w, h), 4)
        for u, v in self.cfg["calibration"]["targets"]:
            self._target((int(u * w), int(v * h)), max(12, h // 50), DIM)

        with pipe.lock:
            contacts = dict(pipe.contacts.contacts)
            hits = list(pipe.contacts.recent_hits)
        t_scan = pipe.result.scan.t if pipe.result else now
        for t_hit, u, v in hits:
            age = t_scan - t_hit
            if 0 <= age < 0.8:
                pg.draw.circle(scr, FOREGROUND, (u * w, v * h), int(20 + age * h * 0.12), 3)
        for cid, (u, v) in contacts.items():
            trail = self._trails.setdefault(cid, [])
            trail.append((u * w, v * h))
            del trail[:-80]
        for cid in [c for c in self._trails if c not in contacts]:
            del self._trails[cid]
        for cid, trail in self._trails.items():
            if len(trail) > 1:
                pg.draw.lines(scr, CONTACT, False, trail, 3)
            x, y = trail[-1]
            pg.draw.circle(scr, CONTACT, (x, y), max(18, h // 40), 4)
            pg.draw.line(scr, CONTACT, (x - 30, y), (x + 30, y), 1)
            pg.draw.line(scr, CONTACT, (x, y - 30), (x, y + 30), 1)
            self.text(f"#{cid}", (x + 26, y - 34), max(16, h // 48), TEXT)

        big = max(18, h // 40)
        if pipe.tracker.h is None:
            self.text("Noch nicht kalibriert – Esc, dann Taste C", (w // 2, h // 2), big, WARN, True, "center")
        else:
            self.text("Testbild: Berührungen sollten genau unter der Hand erscheinen", (w // 2, 24), big, DIM, anchor="midtop")
        self.text("Esc oder T: zurück", (w // 2, h - 20), max(14, h // 54), DIM, anchor="midbottom")


def main(argv=None) -> None:
    default_cfg = Path(__file__).resolve().parent.parent / "lidarwall.json"
    ap = argparse.ArgumentParser(description="Interaktive Projektionswand mit 2D-LiDAR (STL-27L / LD19 über UDP-Bridge)")
    ap.add_argument("--config", default=str(default_cfg), help="Einstellungsdatei (wird angelegt)")
    ap.add_argument("--bridge", help="Name oder IP der Bridge, optional mit :Port (Vorgabe: lidar-bridge.local)")
    ap.add_argument("--port", type=int, help="UDP-Port, auf dem empfangen wird (Vorgabe: 9876)")
    ap.add_argument("--monitor", type=int, help="Nummer der Anzeige mit der Projektion (ab 1, siehe --list-monitors)")
    ap.add_argument("--list-monitors", action="store_true", help="Anzeigen auflisten und beenden")
    ap.add_argument("--headless", action="store_true", help="ohne Fenster laufen (braucht eine fertige Kalibrierung)")
    args = ap.parse_args(argv)

    enable_dpi_awareness()
    if args.list_monitors:
        for i, m in enumerate(list_monitors()):
            print(f"{i + 1}: {m}")
        return

    cfg = Config(args.config)
    if args.bridge is not None:
        cfg["bridge_host"] = args.bridge
    if args.port is not None:
        cfg["udp_port"] = args.port
    if args.monitor is not None:
        cfg["monitor"] = args.monitor - 1
    pipe = Pipeline(cfg)
    if args.headless:
        run_headless(pipe)
    else:
        App(pipe).run()


if __name__ == "__main__":
    main(sys.argv[1:])
