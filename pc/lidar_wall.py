"""Interaktive Projektionswand mit 2D-LiDAR – Start der PC-Software.

    python lidar_wall.py                  Live-Ansicht (Tasten stehen im Fenster)
    python lidar_wall.py --list-monitors  Anzeigen auflisten
    python lidar_wall.py --headless       ohne Fenster, für den Dauerbetrieb
"""
from lidarwall.app import main

if __name__ == "__main__":
    main()
