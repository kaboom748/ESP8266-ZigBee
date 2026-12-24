// SPDX-License-Identifier: GPL-3.0-or-later
// Radio154 0.3.20 | ESP8266 core 3.1.2 | LOLIN(WEMOS) D1 R2 & mini
// CPU 160 MHz | MMU 16KB cache + 48KB IRAM (IRAM) | 4MB (FS:2MB OTA:~1019KB)
// Erase Flash: Only Sketch | Close Serial Monitor before opening Radio154-0.3.20.html
// Zigbee and boost commands use experimental 320 MHz windows above the rated
// clock. To disable them, comment out RADIO154_CLOCK_LAB in src/ClockLab.h.

#include "src/Radio154.h"
#include "src/Protocol.h"

void setup() { Serial.begin(115200); protocol::start(); }
void loop() { protocol::poll(); }
