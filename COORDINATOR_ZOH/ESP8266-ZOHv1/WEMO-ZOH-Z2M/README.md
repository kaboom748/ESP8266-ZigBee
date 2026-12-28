# WEMO-ZOH-Z2M

The SPI master transmits Zigbee frames and handles MAC acknowledgments. Connect its USB serial port to Zigbee2MQTT using the `zoh` adapter at **500,000 baud, 8N1** with hardware flow control disabled. Stop Zigbee2MQTT before opening this port for maintenance.

Use this sketch with **WEMO-SPI-SLAVE** from the same release. Both boards must be powered. This experimental coordinator uses a host running Zigbee2MQTT with ZOH support.

## Build in Arduino IDE

Open [WEMO-ZOH-Z2M.ino](WEMO-ZOH-Z2M.ino) and keep the entire `src/` directory beside it. The sketch is self-contained with the ESP8266 board package installed.

| Setting | Value |
| --- | --- |
| ESP8266 Arduino core | 3.1.2 |
| Board | LOLIN(WEMOS) D1 R2 & mini |
| CPU Frequency | 160 MHz |
| MMU | 16KB cache + 48KB IRAM (IRAM) |
| Flash Size | 4MB (FS:2MB OTA:~1019KB) |
| Flash Mode / Frequency | DIO / 40 MHz (board defaults) |
| IRAM occupied by code | 44,955 of 49,152 bytes |

Select the MMU option **without a second heap**. The firmware temporarily overclocks the CPU to 320 MHz during critical radio operations, then restores 160 MHz. This overclock is outside the standard operating range. Keep the IDE at 160 MHz.

To compile with Arduino CLI, run this command from the parent directory of the sketch.

```sh
arduino-cli compile --fqbn esp8266:esp8266:d1_mini:xtal=160,mmu=4816,eesz=4M2M WEMO-ZOH-Z2M
```

## Reference firmware

The [firmware image](build/esp8266.esp8266.d1_mini/WEMO-ZOH-Z2M.ino.bin) matches the verified TX flash recorded on December 27, 2026 at 20:39. Check its SHA-256 against the [V1 checksums](../README.md#firmware-files-and-checksums). Each board uses its own image.

## Wiring

| Signal | WEMO-ZOH-Z2M | WEMO-SPI-SLAVE |
| --- | --- | --- |
| Clock | D5 | D5 |
| MISO | D6 | D6 |
| MOSI | D7 | D7 |
| Chip select | D1 | D8 |
| ACK request / block ready | D2 | D2 |
| TX active / SPI confirmation | D0 | D1 |
| Ground | GND | GND |
