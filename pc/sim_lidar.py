"""LiDAR-Simulator: sendet dieselben UDP-Datagramme wie die ESP32-Bridge.

Damit lässt sich die PC-Software ohne Sensor ausprobieren:

    Fenster 1:  python sim_lidar.py
    Fenster 2:  python lidar_wall.py

Im Simulator-Fenster ist die Wand zu sehen (5 × 3 m):
    linke Maustaste halten   Hand an der Wand (ziehen = wischen)
    rechte Maustaste         Ballwurf, 40 ms in der Scan-Ebene – wird wie in echt nicht immer gesehen
    K                        berührt 9 s später nacheinander die vier Kalibrierziele
                             (K drücken, dann gleich in der Wand-Software C)
    Esc                      beenden
"""
from __future__ import annotations

import argparse
import math
import os
import socket
import threading
import time

from lidarwall.config import DEFAULTS
from lidarwall.simulation import LidarSim, Scene


def send_loop(sim: LidarSim, target, stop: threading.Event) -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    t0 = time.perf_counter()
    while not stop.is_set():
        due = time.perf_counter() - t0
        if due - sim.time > 1.0:                # Rechner war kurz weg: nicht alles nachholen
            sim.k = int(due * sim.POINT_RATE)
        while sim.time < due:
            try:
                sock.sendto(sim.datagram(), target)
            except OSError:
                pass
        time.sleep(0.003)


def main() -> None:
    ap = argparse.ArgumentParser(description="LiDAR-Simulator für die Wand-Software")
    ap.add_argument("--target", default="127.0.0.1:9876", help="Empfänger als IP:Port")
    ap.add_argument("--rotation", type=float, default=143.0, help="Einbaulage des Sensors in Grad")
    ap.add_argument("--mirrored", action="store_true", help="Sensor von hinten montiert")
    ap.add_argument("--demo", action="store_true", help="ohne Fenster: eine Hand kreist über die Wand")
    args = ap.parse_args()
    host, _, port = args.target.rpartition(":")

    scene = Scene(mount_rot_deg=args.rotation, mirrored=args.mirrored)
    sim = LidarSim(scene)
    stop = threading.Event()
    threading.Thread(target=send_loop, args=(sim, (host, int(port)), stop), daemon=True).start()
    print(f"Simulator sendet an {host}:{port} (Strg+C oder Esc beendet)")

    if args.demo:
        try:
            while True:
                a = time.perf_counter() * 0.8
                scene.live = [(2500 + 1500 * math.cos(a), 1500 + 900 * math.sin(a), 40.0)]
                time.sleep(0.01)
        except KeyboardInterrupt:
            return

    os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
    import pygame

    pygame.init()
    scale = 0.16                                  # Pixel pro mm
    pad = 40
    w, h = int(scene.width * scale), int(scene.height * scale)
    screen = pygame.display.set_mode((w + 2 * pad, h + 2 * pad))
    pygame.display.set_caption("LiDAR-Simulator – Wand 5 × 3 m")
    font = pygame.font.Font(None, 20)
    clock = pygame.time.Clock()
    targets = DEFAULTS["calibration"]["targets"]

    def to_wall(pos):
        return (pos[0] - pad) / scale, (pos[1] - pad) / scale

    running = True
    while running:
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT or (ev.type == pygame.KEYDOWN and ev.key == pygame.K_ESCAPE):
                running = False
            elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 3:
                x, y = to_wall(ev.pos)
                scene.add(x, y, 50.0, sim.time, sim.time + 0.04)
            elif ev.type == pygame.KEYDOWN and ev.key == pygame.K_k:
                t = sim.time + 9.0
                for u, v in targets:
                    scene.add_uv(u, v, 40.0, t, t + 1.6)
                    t += 3.0
        if pygame.mouse.get_pressed()[0]:
            x, y = to_wall(pygame.mouse.get_pos())
            scene.live = [(x, y, 40.0)]
        else:
            scene.live = []
        now = sim.time
        scene.timed = [o for o in scene.timed if o[4] > now - 1.0]

        screen.fill((16, 18, 22))
        pygame.draw.rect(screen, (40, 46, 56), (pad, pad, w, h))
        pygame.draw.rect(screen, (72, 200, 130), (pad, pad, w, h), 2)
        sx, sy = scene.sensor
        pygame.draw.circle(screen, (230, 230, 230), (pad + sx * scale, pad + sy * scale), 6)
        for u, v in targets:
            c = (pad + u * w, pad + v * h)
            pygame.draw.circle(screen, (110, 118, 130), c, 9, 1)
        for x, y, r in scene.live:
            pygame.draw.circle(screen, (255, 96, 80), (pad + x * scale, pad + y * scale), max(4, r * scale))
        for x, y, r, t0, t1 in scene.timed:
            if t0 <= now < t1:
                pygame.draw.circle(screen, (255, 208, 64), (pad + x * scale, pad + y * scale), max(4, r * scale))
        screen.blit(font.render("links halten: Hand · rechts: Ball · K: Kalibrierziele · Esc: Ende", True, (150, 156, 168)), (pad, 12))
        pygame.display.flip()
        clock.tick(60)
    stop.set()
    pygame.quit()


if __name__ == "__main__":
    main()
