/*
 * LiDAR UART → WLAN UDP Bridge
 *
 * Sensor:  LDROBOT STL-27L (D800, youyeetoo FHL-LD19 Plus); LD19/LD06 mit LIDAR_BAUD 230400
 * Board:   ESP32 DevKit V1 oder ESP32-S3 (Arduino-ESP32 Core 3.x, geprüft mit 3.3.12)
 *
 * Was die Bridge tut:
 *   1. liest den LiDAR-Datenstrom über einen Hardware-UART,
 *   2. sucht darin die 47-Byte-Messpakete (0x54 0x2C … CRC8) und verwirft kaputte,
 *   3. bündelt FRAMES_PER_DATAGRAM Pakete und schickt sie per UDP an jeden PC,
 *      der sich mit "LDSUB" angemeldet hat.
 *
 * UDP-Protokoll (Port UDP_PORT, siehe config.h):
 *   PC → Bridge   "LDSUB"   anmelden / Anmeldung auffrischen (mind. alle 5 s)
 *   PC → Bridge   "LDBYE"   abmelden
 *   Bridge → PC   Daten:    'L' 'D' 'B' '1' | seq (uint16 LE) | Anzahl Pakete (uint8) | 0
 *                           gefolgt von Anzahl × 47 Byte unveränderten LiDAR-Paketen
 *   Bridge → alle "LDBRIDGE1 name=… ip=… rssi=… fps=… hz=… crc=… drop=… subs=… up=…"
 *                           einmal pro Sekunde (Broadcast und an alle Angemeldeten)
 *
 * Status-LED: schnelles Blinken = kein WLAN · langsames Blinken = keine LiDAR-Daten
 *             kurzer Blitz alle 2 s = wartet auf PC · Dauerlicht = sendet
 */
#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <lwip/sockets.h>
#include <errno.h>
#include "config.h"

// ───────────── LDROBOT-Protokoll ─────────────
static const uint8_t LD_HEADER    = 0x54;
static const uint8_t LD_VERLEN    = 0x2C;   // Pakettyp 1, 12 Messpunkte
static const size_t  LD_FRAME_LEN = 47;

static uint8_t crcTable[256];

static void crcInit() {
  // CRC-8, Polynom 0x4D, Startwert 0 – erzeugt dieselbe Tabelle wie im LDROBOT-Handbuch.
  for (int i = 0; i < 256; i++) {
    uint8_t c = (uint8_t)i;
    for (int b = 0; b < 8; b++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x4D) : (uint8_t)(c << 1);
    crcTable[i] = c;
  }
}

static inline uint8_t crc8(const uint8_t *p, size_t n) {
  uint8_t c = 0;
  while (n--) c = crcTable[c ^ *p++];
  return c;
}

// ───────────── Zustand ─────────────
static HardwareSerial LidarSerial(1);

static const size_t HDR_LEN = 8;
static uint8_t  dgram[HDR_LEN + FRAMES_PER_DATAGRAM * LD_FRAME_LEN];
static uint8_t  dgramFrames  = 0;
static uint32_t dgramStartMs = 0;
static uint16_t dgramSeq     = 0;

static uint8_t rxBuf[1024];
static size_t  rxLen = 0;

struct Target {
  uint32_t ip;          // Netzwerk-Bytereihenfolge
  uint16_t port;        // Netzwerk-Bytereihenfolge
  uint32_t lastSeenMs;
  bool     active;
  bool     permanent;
};
static const int      MAX_TARGETS       = 3;
static const uint32_t TARGET_TIMEOUT_MS = 5000;
static Target targets[MAX_TARGETS];

static int  sock     = -1;
static bool netReady = false;
static uint32_t lastWifiAttemptMs = 0;

static uint32_t statFrames = 0, statCrcErr = 0, statSkipped = 0;
static uint32_t statSent = 0, statSendFail = 0;
static uint32_t lastFrameMs = 0;
static uint16_t lidarSpeedDps = 0;   // Grad pro Sekunde aus dem letzten Paket

// ───────────── UDP ─────────────
static void closeSocket() {
  if (sock >= 0) {
    close(sock);
    sock = -1;
  }
}

static bool openSocket() {
  closeSocket();
  sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (sock < 0) {
    Serial.printf("[udp] socket() fehlgeschlagen, errno %d\n", errno);
    return false;
  }
  int yes = 1;
  setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes));
  struct sockaddr_in local;
  memset(&local, 0, sizeof(local));
  local.sin_family      = AF_INET;
  local.sin_port        = htons(UDP_PORT);
  local.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(sock, (struct sockaddr *)&local, sizeof(local)) < 0) {
    Serial.printf("[udp] bind() fehlgeschlagen, errno %d\n", errno);
    closeSocket();
    return false;
  }
  // Nicht blockierend: ein voller WLAN-Sendepuffer darf den UART nicht aufhalten.
  fcntl(sock, F_SETFL, O_NONBLOCK);
  return true;
}

static bool sendTo(uint32_t ip, uint16_t port, const void *data, size_t len) {
  if (sock < 0) return false;
  struct sockaddr_in to;
  memset(&to, 0, sizeof(to));
  to.sin_family      = AF_INET;
  to.sin_port        = port;
  to.sin_addr.s_addr = ip;
  return sendto(sock, data, len, 0, (struct sockaddr *)&to, sizeof(to)) == (int)len;
}

static int activeTargets() {
  int n = 0;
  for (int i = 0; i < MAX_TARGETS; i++) n += targets[i].active ? 1 : 0;
  return n;
}

static void subscribe(uint32_t ip, uint16_t port) {
  int freeSlot = -1;
  for (int i = 0; i < MAX_TARGETS; i++) {
    if (targets[i].active && targets[i].ip == ip && targets[i].port == port) {
      targets[i].lastSeenMs = millis();
      return;
    }
    if (!targets[i].active && freeSlot < 0) freeSlot = i;
  }
  if (freeSlot < 0) return;   // alle Plätze belegt
  targets[freeSlot] = { ip, port, millis(), true, false };
  Serial.printf("[udp] Empfänger angemeldet: %s:%u\n", IPAddress(ip).toString().c_str(), ntohs(port));
}

static void unsubscribe(uint32_t ip, uint16_t port) {
  for (int i = 0; i < MAX_TARGETS; i++) {
    if (targets[i].active && !targets[i].permanent && targets[i].ip == ip && targets[i].port == port) {
      targets[i].active = false;
      Serial.printf("[udp] Empfänger abgemeldet: %s\n", IPAddress(ip).toString().c_str());
    }
  }
}

// Anmeldungen entgegennehmen und abgelaufene Empfänger entfernen.
static void controlService() {
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  if (now - lastMs < 50) return;
  lastMs = now;
  if (sock >= 0) {
    for (int i = 0; i < 4; i++) {
      char buf[32];
      struct sockaddr_in from;
      socklen_t fromLen = sizeof(from);
      int n = recvfrom(sock, buf, sizeof(buf), 0, (struct sockaddr *)&from, &fromLen);
      if (n < 5) break;
      if (memcmp(buf, "LDSUB", 5) == 0) subscribe(from.sin_addr.s_addr, from.sin_port);
      else if (memcmp(buf, "LDBYE", 5) == 0) unsubscribe(from.sin_addr.s_addr, from.sin_port);
    }
  }
  for (int i = 0; i < MAX_TARGETS; i++) {
    if (targets[i].active && !targets[i].permanent && now - targets[i].lastSeenMs > TARGET_TIMEOUT_MS) {
      targets[i].active = false;
      Serial.printf("[udp] Empfänger %s meldet sich nicht mehr\n", IPAddress(targets[i].ip).toString().c_str());
    }
  }
}

static void flushDatagram() {
  if (dgramFrames == 0) return;
  dgram[0] = 'L'; dgram[1] = 'D'; dgram[2] = 'B'; dgram[3] = '1';
  dgram[4] = (uint8_t)(dgramSeq & 0xFF);
  dgram[5] = (uint8_t)(dgramSeq >> 8);
  dgram[6] = dgramFrames;
  dgram[7] = 0;
  size_t len = HDR_LEN + (size_t)dgramFrames * LD_FRAME_LEN;
  if (netReady) {
    for (int i = 0; i < MAX_TARGETS; i++) {
      if (!targets[i].active) continue;
      if (sendTo(targets[i].ip, targets[i].port, dgram, len)) statSent++;
      else statSendFail++;
    }
  }
  dgramSeq++;        // läuft auch ohne Empfänger weiter: der PC erkennt Lücken an der Nummer
  dgramFrames = 0;
}

// ───────────── LiDAR lesen ─────────────
static inline void appendFrame(const uint8_t *frame) {
  if (dgramFrames == 0) dgramStartMs = millis();
  memcpy(dgram + HDR_LEN + (size_t)dgramFrames * LD_FRAME_LEN, frame, LD_FRAME_LEN);
  dgramFrames++;
  statFrames++;
  lastFrameMs   = millis();
  lidarSpeedDps = (uint16_t)(frame[2] | (frame[3] << 8));
  if (dgramFrames >= FRAMES_PER_DATAGRAM) flushDatagram();
}

static void pumpLidar() {
  int avail = LidarSerial.available();
  while (avail > 0) {
    size_t space = sizeof(rxBuf) - rxLen;
    size_t want  = (size_t)avail < space ? (size_t)avail : space;
    size_t got   = LidarSerial.read(rxBuf + rxLen, want);
    if (got == 0) break;
    rxLen += got;

    size_t pos = 0;
    while (rxLen - pos >= LD_FRAME_LEN) {
      const uint8_t *p = rxBuf + pos;
      if (p[0] == LD_HEADER && p[1] == LD_VERLEN) {
        if (crc8(p, LD_FRAME_LEN - 1) == p[LD_FRAME_LEN - 1]) {
          appendFrame(p);
          pos += LD_FRAME_LEN;
          continue;
        }
        statCrcErr++;
      }
      pos++;            // kein gültiges Paket an dieser Stelle: ein Byte weiter suchen
      statSkipped++;
    }
    if (pos > 0) {
      rxLen -= pos;
      memmove(rxBuf, rxBuf + pos, rxLen);
    }
    avail = LidarSerial.available();
  }
}

// ───────────── WLAN ─────────────
static void wifiStart() {
#if USE_SOFT_AP
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD, AP_CHANNEL, 0, 2);
  Serial.printf("[wifi] eigenes WLAN \"%s\", IP %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
#else
  WiFi.persistent(false);
  WiFi.setHostname(HOSTNAME);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);            // kein Modem-Sleep: sonst bis zu ~100 ms Latenz pro Paket
  WiFi.setAutoReconnect(true);
#if USE_STATIC_IP
  IPAddress ip, gw, mask;
  if (ip.fromString(STATIC_IP) && gw.fromString(STATIC_GW) && mask.fromString(STATIC_MASK)) {
    WiFi.config(ip, gw, mask);
  }
#endif
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("[wifi] verbinde mit \"%s\" ...\n", WIFI_SSID);
#endif
  lastWifiAttemptMs = millis();
}

static void netUp() {
  netReady = openSocket();
  MDNS.end();
  if (MDNS.begin(HOSTNAME)) MDNS.addService("lidar", "udp", UDP_PORT);
}

static void wifiService() {
#if USE_SOFT_AP
  if (!netReady) netUp();
#else
  bool up = WiFi.status() == WL_CONNECTED;
  uint32_t now = millis();
  if (up && !netReady) {
    netUp();
    Serial.printf("[wifi] verbunden: IP %s, %d dBm → %s.local\n",
                  WiFi.localIP().toString().c_str(), (int)WiFi.RSSI(), HOSTNAME);
  } else if (!up && netReady) {
    netReady = false;
    lastWifiAttemptMs = now;
    Serial.println("[wifi] Verbindung verloren");
  } else if (!up && now - lastWifiAttemptMs > 10000) {
    lastWifiAttemptMs = now;
    Serial.println("[wifi] neuer Verbindungsversuch ...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
#endif
}

// ───────────── Status ─────────────
static bool lidarAlive() {
  return statFrames > 0 && millis() - lastFrameMs < 1000;
}

static void statusService() {
  static uint32_t lastMs = 0, lastFrames = 0, tick = 0;
  uint32_t now = millis();
  if (now - lastMs < 1000) return;
  uint32_t dt  = now - lastMs;
  uint32_t fps = (statFrames - lastFrames) * 1000UL / dt;
  lastMs     = now;
  lastFrames = statFrames;

#if USE_SOFT_AP
  IPAddress ip = WiFi.softAPIP();
  int rssi = 0;
#else
  IPAddress ip = WiFi.localIP();
  int rssi = netReady ? (int)WiFi.RSSI() : 0;
#endif
  char msg[200];
  int n = snprintf(msg, sizeof(msg),
                   "LDBRIDGE1 name=%s ip=%s rssi=%d fps=%lu hz=%.1f crc=%lu drop=%lu subs=%d up=%lu",
                   HOSTNAME, ip.toString().c_str(), rssi, (unsigned long)fps,
                   lidarAlive() ? lidarSpeedDps / 360.0f : 0.0f,
                   (unsigned long)statCrcErr, (unsigned long)statSendFail,
                   activeTargets(), (unsigned long)(now / 1000));
  if (n > (int)sizeof(msg) - 1) n = sizeof(msg) - 1;
  if (netReady) {
    sendTo(IPADDR_BROADCAST, htons(UDP_PORT), msg, n);
    for (int i = 0; i < MAX_TARGETS; i++) {
      if (targets[i].active) sendTo(targets[i].ip, targets[i].port, msg, n);
    }
  }
  if (++tick % 5 == 0) {
    Serial.println(msg);
    if (!lidarAlive()) {
      Serial.printf("[lidar] keine gültigen Pakete an GPIO %d – Verkabelung (Tx→RX, GND, 5 V) und LIDAR_BAUD prüfen\n",
                    LIDAR_RX_PIN);
    }
  }
}

static void ledService() {
#if LED_PIN >= 0
  uint32_t now = millis();
  bool on;
  if (!netReady)                 on = (now / 100) % 2;      // kein WLAN
  else if (!lidarAlive())        on = (now / 500) % 2;      // keine LiDAR-Daten
  else if (activeTargets() == 0) on = (now % 2000) < 80;    // wartet auf PC
  else                           on = true;                 // sendet
  digitalWrite(LED_PIN, on ? HIGH : LOW);
#endif
}

// ───────────── Arduino ─────────────
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\nLiDAR UART→UDP Bridge");
#if LED_PIN >= 0
  pinMode(LED_PIN, OUTPUT);
#endif
  crcInit();

  IPAddress fixed;
  if (strlen(STATIC_TARGET_IP) > 0 && fixed.fromString(STATIC_TARGET_IP)) {
    targets[0] = { (uint32_t)fixed, htons(UDP_PORT), 0, true, true };
    Serial.printf("[udp] fester Empfänger %s:%d\n", STATIC_TARGET_IP, UDP_PORT);
  }

  // Der Puffer muss vor begin() vergrößert werden. TX bleibt unbelegt (−1):
  // der Sensor sendet nur, er empfängt nichts.
  LidarSerial.setRxBufferSize(LIDAR_RX_BUFFER);
  LidarSerial.begin(LIDAR_BAUD, SERIAL_8N1, LIDAR_RX_PIN, -1);
  LidarSerial.setRxFIFOFull(LIDAR_RX_FIFO_FULL);
  Serial.printf("[lidar] UART1 RX an GPIO %d, %d Baud\n", LIDAR_RX_PIN, LIDAR_BAUD);

  wifiStart();
}

void loop() {
  wifiService();
  pumpLidar();
  if (dgramFrames > 0 && millis() - dgramStartMs >= FLUSH_TIMEOUT_MS) flushDatagram();
  controlService();
  statusService();
  ledService();
  if (LidarSerial.available() == 0) delay(1);   // gibt Rechenzeit an den WLAN-Task ab
}
