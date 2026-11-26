# LiDAR-Wand: interaktive Projektionsfläche mit 2D-LiDAR

Ein 2D-LiDAR (LDROBOT STL-27L, verkauft auch als D800 und youyeetoo FHL-LD19 Plus) scannt
wenige Zentimeter vor einer Projektionswand. Ein ESP32 schickt die Messdaten per WLAN an
den PC. Dort werden Hände und Bälle erkannt und als Maus, Windows-Touch oder TUIO
weitergegeben.

```
 LiDAR ──UART 921600──▶ ESP32 ──WLAN/UDP──▶ PC: lidar_wall.py ──▶ Maus · Windows-Touch · TUIO
 (oben mittig)          (Bridge)            Hintergrund · Cluster · Tracking · Kalibrierung
```

| Ordner | Inhalt |
|---|---|
| `firmware/lidar_udp_bridge/` | ESP32-Sketch (Arduino IDE oder PlatformIO), Einstellungen in `config.h` |
| `pc/` | PC-Software `lidar_wall.py`, Simulator `sim_lidar.py`, Tests |

**Stand:** Die Firmware läuft auf einem ESP32 DevKit mit echtem STL-27L: 1800 Pakete/s,
keine CRC-Fehler, die Daten kommen per WLAN am PC an. Für den ESP32-S3 ist sie nur
kompiliert. Die PC-Software ist gegen einen simulierten Sensor getestet, Windows-Touch und
Maus zusätzlich real unter Windows 11. Kalibrierung und Tracking an einer echten Wand
stehen noch aus.

---

## 1. Anschlussplan

Der Stecker des STL-27L ist ein ZH1.5T-4P (1,5 mm Raster):

| LiDAR-Pin | Signal | Pegel | geht an |
|---|---|---|---|
| 1 | **Tx** (Daten vom LiDAR) | 3,3 V (max. 3,5 V) | ESP32 **GPIO16** („RX2“ am DevKit V1), ESP32-S3: **GPIO18** |
| 2 | **PWM** (Motordrehzahl) | 0–3,3 V | **GND** – dann regelt der Sensor selbst auf 10 Hz |
| 3 | **GND** | 0 V | gemeinsame Masse von Netzteil und ESP32 |
| 4 | **P5V** | 4,5–5,5 V, ≤ 290 mA | **+5 V** vom Netzteil |

```
 5-V-Netzteil (+) ───┬────────────── LiDAR Pin 4 (P5V)
                     ├────────────── ESP32 „VIN“ / „5V“
                     └──┤├── 470–1000 µF (Elko, + an 5 V) ──┐
 5-V-Netzteil (−) ───┬──────────────────────────────────────┘
                     ├────────────── LiDAR Pin 3 (GND)
                     ├────────────── LiDAR Pin 2 (PWM)
                     └────────────── ESP32 GND

 LiDAR Pin 1 (Tx) ────────────────── ESP32 GPIO16 (RX2)
```

Der Sensor sendet nur, er empfängt nichts. Eine Leitung vom ESP32 zum LiDAR gibt es
deshalb nicht.

### Vor dem ersten Einschalten prüfen

1. **Pins zuordnen.** Die Kabelfarben sind nicht genormt. Maßgeblich ist die Position im
   Stecker laut Datenblatt-Zeichnung bzw. die Beschriftung der mitgelieferten
   USB-Adapterplatine. Die beiden äußeren Adern sind immer Tx und 5 V, die beiden inneren
   PWM und GND. Beim Kabel dieses Aufbaus (Schwarz – Weiß – Grün – Rot) war Schwarz = Tx,
   Weiß = PWM, Grün = GND, Rot = 5 V. Schwarz ist dort also **nicht** Masse.
2. **Pegel messen.** Sensor am mitgelieferten USB-Adapter betreiben und mit dem Multimeter
   gegen GND messen: P5V ≈ 5 V, PWM ≈ 0 V, Tx **höchstens 3,5 V** (im Betrieb zeigt das
   Multimeter wegen der laufenden Daten meist 1,5–3 V). Zeigt Tx dagegen rund 5 V, gehört
   ein Spannungsteiler dazwischen (1 kΩ in Reihe, 2 kΩ nach GND), sonst nimmt der ESP32
   Schaden.
3. **Niemals** 5 V an einen GPIO des ESP32 legen und den Sensor nicht aus dem 3V3-Pin
   versorgen.
4. **GPIO16** ist nur bei WROOM-Modulen frei (DevKit V1). Bei WROVER-Modulen hängt dort
   der PSRAM – dann z. B. GPIO26 nehmen und `LIDAR_RX_PIN` in `config.h` anpassen.

### Stromversorgung

- LiDAR ≤ 290 mA plus ESP32 mit WLAN (Spitzen um 400 mA): ein 5-V-/2-A-Netzteil reicht
  bequem. Der Elko fängt den Motoranlauf und die Sendespitzen ab.
- Powerbanks schalten bei zu wenig Last ab. Mit rund 0,4 A Dauerlast bleibt das hier
  üblicherweise aus – vor dem Einbau trotzdem eine Stunde laufen lassen.
- Sitzt das Netzteil unten und der Sensor in 3 m Höhe: mindestens 0,5 mm² Querschnitt,
  sonst kommen oben weniger als die nötigen 4,5 V an.
- Zum Flashen entweder USB **oder** Netzteil anschließen. Beides gleichzeitig vertragen
  die meisten DevKits (Diode am USB-Eingang), garantiert ist es nicht.
- Leitung LiDAR → ESP32 kurz halten (unter 30 cm). Der ESP32 gehört also nach oben zum
  Sensor, nach unten führt nur die 5-V-Leitung.

### Montage

- Sensor oben mittig, Scan-Ebene parallel zur Wand, 2–4 cm davor.
- **Die Neigung muss einstellbar sein.** Laut Datenblatt kann die Scan-Ebene 0,5–2°
  gegenüber dem Gehäuse verkippt sein. Auf 3,9 m bis in die unteren Ecken sind das 3 bis
  14 cm. Kippt die Ebene zur Wand, trifft der Strahl die Wand selbst, lange bevor er die
  Ecken erreicht. Kippt sie weg, löst unten schon eine Hand 15 cm vor der Wand aus.
- Kontrolle in der Live-Ansicht: Bei richtiger Lage sind Boden und Seitenbegrenzung in
  voller Entfernung als Linien zu sehen. Ein Brett flach an die Wand halten und in allen
  vier Ecken prüfen, ab welchem Abstand es auftaucht.

---

## 2. Firmware (ESP32)

Einstellungen stehen in [`firmware/lidar_udp_bridge/config.h`](firmware/lidar_udp_bridge/config.h).
Die WLAN-Zugangsdaten gehören in eine eigene Datei `firmware/lidar_udp_bridge/secrets.h`,
die nicht ins Repository wandert:

```cpp
#define WIFI_SSID     "MeinWLAN"
#define WIFI_PASSWORD "MeinPasswort"
```

**Arduino IDE:** Boardpaket „esp32 by Espressif“ in Version 3.x installieren (geprüft
mit 3.3.12), `lidar_udp_bridge.ino` öffnen, Board „ESP32 Dev Module“ (bzw. „ESP32S3 Dev
Module“) und den COM-Port wählen, hochladen.

**PlatformIO:**

```
cd firmware
pio run -e esp32dev -t upload      # ESP32 DevKit V1
pio run -e esp32s3  -t upload      # ESP32-S3 DevKitC-1
pio device monitor
```

Der serielle Monitor (115200 Baud) zeigt alle 5 Sekunden eine Statuszeile:

```
LDBRIDGE1 name=lidar-bridge ip=192.168.1.60 rssi=-52 fps=1800 hz=10.0 crc=0 drop=0 subs=1 up=125
```

`fps` muss beim STL-27L bei 1800 liegen (21.600 Punkte/s ÷ 12), `crc` und `drop` sollten
nicht laufend steigen.

| Status-LED (DevKit V1, GPIO 2) | Bedeutung |
|---|---|
| schnelles Blinken | kein WLAN |
| langsames Blinken | WLAN da, aber keine gültigen LiDAR-Pakete (Verkabelung, Baudrate) |
| kurzer Blitz alle 2 s | alles bereit, wartet auf den PC |
| Dauerlicht | sendet |

Was die Bridge tut: UART mit 921.600 Baud und 8 KB Puffer lesen, die 47-Byte-Pakete
suchen und per CRC prüfen, je 24 Pakete (1128 Byte) zu einem UDP-Datagramm bündeln – das
sind 75 Datagramme pro Sekunde. WLAN-Stromsparen ist abgeschaltet. Gesendet wird gezielt
an jeden PC, der sich angemeldet hat, nicht als Broadcast: Broadcasts laufen im WLAN mit
der niedrigsten Datenrate und würden das Netz bei 85 KB/s spürbar belasten.

Ohne Router geht es auch: `USE_SOFT_AP 1` in `config.h`, dann spannt der ESP32 ein eigenes
WLAN auf und ist unter `192.168.4.1` erreichbar.

### UDP-Protokoll (Port 9876)

| Richtung | Inhalt |
|---|---|
| PC → Bridge | `LDSUB` – anmelden, mindestens alle 5 s wiederholen |
| PC → Bridge | `LDBYE` – abmelden |
| Bridge → PC | `'L' 'D' 'B' '1'`, Zähler (uint16 LE), Anzahl Pakete (uint8), 0, dann die unveränderten LiDAR-Pakete |
| Bridge → alle | `LDBRIDGE1 name=… ip=… rssi=… fps=… hz=… crc=… drop=… subs=… up=…` – einmal pro Sekunde |

---

## 3. PC-Software

Python 3.10 oder neuer. Am einfachsten: **Doppelklick auf `start.bat`**. Beim ersten Mal
richtet sie eine eigene Python-Umgebung mit den nötigen Paketen ein, danach startet das
Programm sofort.

Von Hand geht es so:

```
cd pc
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
python lidar_wall.py
```

Die Software sucht die Bridge unter `lidar-bridge.local` und meldet sich dort an. Findet
Windows den Namen nicht, die IP aus dem seriellen Monitor angeben:
`python lidar_wall.py --bridge 192.168.1.60`. Fragt die Windows-Firewall beim ersten
Start, den Zugriff für private Netze erlauben.

### Bedienung

| Taste | Funktion |
|---|---|
| `D` | Anzeige wählen, auf der projiziert wird |
| `C` | Kalibrieren (Vollbild auf der Projektion) |
| `B` | Hintergrund neu lernen – die Wand muss frei sein |
| `T` | Testbild: zeigt Berührungen direkt auf der Wand |
| `M` | Modus Touch ↔ Hit |
| `1` `2` `3` | Ausgabe Maus / Windows-Touch / TUIO ein und aus |
| `R` `F`, Mausrad | Ansicht drehen, spiegeln, zoomen |
| `L` | Einstellungsdatei neu laden |
| `S` | Speichern |
| `Strg+Alt+P` | Ausgaben anhalten – wirkt auch, wenn ein anderes Fenster vorn ist |
| `Esc` | Beenden |

### Kalibrieren

1. Mit `D` die Anzeige des Projektors wählen, dann `C`.
2. Die Wand frei machen. Nach 3 Sekunden wird 3 Sekunden lang der leere Hintergrund
   gelernt: Boden, Seitenwände, Rahmen und Stellen, an denen der Strahl die Wand streift.
3. Nacheinander die vier Ziele berühren und knapp eine Sekunde halten – flache Hand oder
   ein Stab, genau auf dem Kreuz. Die oberen Ziele liegen bei 20 % der Höhe (2,4 m bei
   einer 3-m-Wand); Positionen stehen unter `calibration.targets` in der
   Einstellungsdatei.
4. Die Software zeigt die gemessene Größe der Fläche. Weicht sie deutlich von den echten
   Maßen ab, wurde ein Ziel verfehlt: wiederholen.
5. Mit `T` prüfen, ob die Markierung überall unter der Hand liegt.

Die Kalibrierung ist eine Homographie aus den vier Punkten. Einbaulage, Drehrichtung und
eine trapezförmige Projektion sind damit abgedeckt, einzustellen ist nichts.

### Modi

- **Touch:** Ein Objekt in der Scan-Ebene ist ein gedrückter Finger – drücken, ziehen,
  loslassen.
- **Hit:** Jedes neu auftauchende Objekt löst genau einen kurzen Tipp aus. Taucht in den
  nächsten 400 ms im Umkreis von 30 cm wieder etwas auf (der Ball prallt ab oder rutscht
  an der Wand herunter), wird das ignoriert.

### Ausgaben

- **Maus:** Der erste Kontakt bewegt den Zeiger und hält die linke Taste.
- **Windows-Touch:** echte Touch-Eingaben mit bis zu 10 Kontakten. Browser, Unity,
  TouchDesigner und Windows selbst behandeln die Wand wie einen Touchscreen. Fenster, die
  als Administrator laufen, nehmen sie nur an, wenn auch `lidar_wall.py` als Administrator
  läuft.
- **TUIO 1.1** (`/tuio/2Dcur`) an `127.0.0.1:3333`, einstellbar unter `tuio`.

Während Kalibrierung und Testbild sind alle Ausgaben stumm.

### Einstellungen

`pc/lidarwall.json` wird beim ersten Speichern angelegt. Die wichtigsten Werte unter
`tracking`:

| Wert | Vorgabe | Bedeutung |
|---|---|---|
| `bg_margin_mm` | 50 | so viel näher als der Hintergrund muss ein Punkt sein |
| `cluster_gap_mm` | 70 | größerer Abstand zwischen Punkten = zwei Objekte |
| `min_points` | 2 | Messpunkte, ab denen etwas als Objekt zählt (1 = empfindlicher, mehr Fehlauslöser) |
| `max_size_mm` | 450 | breitere Objekte (Rücken, Körper) werden ignoriert |
| `edge_margin` | 0.03 | Rand um die Projektionsfläche, der noch mitzählt |
| `min_hits` | 1 | Scans bis zur Auslösung; 2 ist ruhiger, kostet 100 ms und übersieht Bälle |
| `max_missed` | 1 | so viele Scans darf ein Objekt fehlen, bevor es losgelassen wird |
| `smooth_mm` | 60 | Bewegungen darunter werden geglättet |

Unter `hit`: `tap_ms` (80), `cooldown_ms` (400), `cooldown_radius_mm` (300).

### Ohne Hardware ausprobieren

```
python sim_lidar.py          # Fenster 1: simulierte Wand, Maus = Hand
python lidar_wall.py         # Fenster 2
python tests/test_pipeline.py --balls
```

---

## Grenzen

**Geworfene Bälle.** Der Sensor dreht 10-mal pro Sekunde, der Strahl kommt also nur alle
100 ms an jeder Stelle vorbei. Ein Ball wird nur gesehen, wenn er in diesem Moment in der
Scan-Ebene ist. Gemessen im Simulator (Ball Ø 10 cm, zufällige Position):

| Zeit in der Scan-Ebene | erkannt |
|---|---|
| 15 ms | 13 % |
| 30 ms | 26 % |
| 60 ms | 57 % |
| ab 100 ms | 100 % |

Die Zeit ergibt sich aus Hin- und Rückweg durch den Abstand zwischen Ebene und Wand plus
der Kontaktzeit: Bei 3 cm Abstand und 8 m/s sind das rund 15 ms. Was hilft:

- Scan-Ebene für Ballspiele weiter vor die Wand setzen (10 cm bei 5 m/s ≈ 50 ms),
- weiche, große, langsame Bälle; Klettbälle oder Sandsäckchen, die an der Wand bleiben,
- der Sensor lässt sich über den PWM-Pin auf bis zu 13 Hz stellen (hier nicht eingebaut),
- für zuverlässige Treffer bei harten Würfen einen Scanner mit 30–40 Hz oder eine Kamera.

**Finger.** Die Messpunkte liegen in 4 m Entfernung 12 mm auseinander. Ein einzelner
Finger liefert dort ein bis zwei Punkte, eine Hand acht bis zehn. Nahe am Sensor reicht
ein Finger, in den unteren Ecken braucht es eher die Hand.

**Abschattung.** Was vom Sensor aus hinter einem anderen Objekt liegt, ist unsichtbar.

**Verzögerung.** Bis zu 100 ms, bis der Strahl vorbeikommt, plus 13 ms Bündelung plus
WLAN. Die Auswertung selbst dauert unter 1 ms. Sie startet, sobald der Strahl die
Projektionsfläche verlassen hat, nicht erst am Ende der Umdrehung.

---

## Fehlersuche

| Beobachtung | Ursache |
|---|---|
| LED blinkt langsam, `fps=0` | Tx und GND prüfen; `LIDAR_BAUD` (STL-27L: 921600, LD19/LD06: 230400); dreht der Sensor? |
| Sensor dreht nicht | PWM-Pin liegt nicht auf GND oder die 5 V brechen ein |
| `crc` steigt ständig | Leitung zu lang oder schlechte Masse; `LIDAR_RX_FIFO_FULL` kleiner stellen |
| PC zeigt „keine Daten“ | `--bridge <IP>` angeben; PC und ESP32 im selben Netz? Gast-WLANs trennen Geräte voneinander |
| Verluste steigen | schwaches WLAN (`rssi` unter −70 dBm); 2,4-GHz-Kanal wechseln oder `USE_SOFT_AP` |
| Dauerkontakt an einer Stelle | etwas hat sich verändert: `B` drücken |
| Berührung liegt versetzt | neu kalibrieren; Neigung des Sensors prüfen |
| Windows-Touch kommt in einem Programm nicht an | das Zielfenster läuft als Administrator |
