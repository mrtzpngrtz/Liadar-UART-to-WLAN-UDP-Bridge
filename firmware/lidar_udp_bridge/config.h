// Einstellungen der LiDAR-UART→UDP-Bridge.
// Alles, was du anpassen musst, steht in dieser Datei.
#pragma once

// ───────────── WLAN ─────────────
// Zugangsdaten entweder hier eintragen oder (besser, wird nicht eingecheckt)
// eine Datei "secrets.h" daneben legen:
//   #define WIFI_SSID     "MeinWLAN"
//   #define WIFI_PASSWORD "MeinPasswort"
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef WIFI_SSID
#define WIFI_SSID     "DEIN_WLAN"
#define WIFI_PASSWORD "DEIN_PASSWORT"
#endif

// 1 = der ESP32 spannt ein eigenes WLAN auf (kein Router nötig, PC verbindet sich
//     direkt; der ESP32 hat dann die Adresse 192.168.4.1).
#define USE_SOFT_AP   0
#define AP_SSID       "lidar-bridge"
#define AP_PASSWORD   "bitte-aendern"   // mindestens 8 Zeichen
#define AP_CHANNEL    6

// Name im Netz: der PC findet die Bridge als "lidar-bridge.local".
#define HOSTNAME      "lidar-bridge"

// Feste IP statt DHCP (optional, nur im Router-Betrieb).
#define USE_STATIC_IP 0
#define STATIC_IP     "192.168.1.60"
#define STATIC_GW     "192.168.1.1"
#define STATIC_MASK   "255.255.255.0"

// ───────────── UDP ─────────────
#define UDP_PORT      9876

// Normalerweise leer lassen: die PC-Software meldet sich selbst an ("LDSUB").
// Mit einer IP hier sendet die Bridge zusätzlich immer an diesen Rechner.
#define STATIC_TARGET_IP ""

// Bündelung: 24 Messpakete × 47 Byte = 1128 Byte Nutzlast pro Datagramm
// (passt ohne Fragmentierung in ein WLAN-Paket). Beim STL-27L sind das 75 Datagramme/s.
#define FRAMES_PER_DATAGRAM 24
// Ein angefangenes Datagramm wird spätestens nach dieser Zeit gesendet.
#define FLUSH_TIMEOUT_MS    15

// ───────────── LiDAR ─────────────
// STL-27L / D800 / FHL-LD19 Plus: 921600.  LD19 / LD06 (ohne "Plus"): 230400.
#define LIDAR_BAUD        921600
#define LIDAR_RX_BUFFER   8192
// UART-Interrupt schon bei 48 Byte im Hardware-FIFO (128 Byte) auslösen:
// lässt Reserve, wenn das WLAN den Prozessor kurz blockiert.
#define LIDAR_RX_FIFO_FULL 48

// RX-Pin des ESP32, an dem die Tx-Leitung des LiDAR hängt.
#ifndef LIDAR_RX_PIN
#if CONFIG_IDF_TARGET_ESP32
#define LIDAR_RX_PIN 16   // ESP32 DevKit V1: Pin "RX2". (WROVER-Module: 16/17 sind belegt → z. B. 26)
#else
#define LIDAR_RX_PIN 18   // ESP32-S3 DevKitC-1. (Nicht 19/20 = USB, nicht 35–37 bei Octal-PSRAM)
#endif
#endif

// Status-LED (−1 = keine). DevKit V1: blaue LED an GPIO 2.
#ifndef LED_PIN
#if CONFIG_IDF_TARGET_ESP32
#define LED_PIN 2
#else
#define LED_PIN -1
#endif
#endif
