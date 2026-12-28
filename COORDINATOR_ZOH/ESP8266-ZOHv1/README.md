# ESP8266 ZOH V1 build and setup guide

[Project overview and screenshots](../README.md) · [Wiring](#3-wire-the-two-boards) · [Zigbee2MQTT](#5-configure-zigbee2mqtt) · [Diagnostics](#7-watch-live-traffic) · [Troubleshooting](#troubleshooting)

**Give Zigbee2MQTT the USB port of board 1 only.** Both boards need power. Board 2 sends the frames it receives to board 1 over six signal wires and a shared ground. You can monitor board 2 over a second USB cable without stopping Zigbee2MQTT.

| Label to put on the board | Sketch to upload | Job |
| --- | --- | --- |
| **1 · Z2M** | [WEMO-ZOH-Z2M.ino](WEMO-ZOH-Z2M/WEMO-ZOH-Z2M.ino) | SPI master, radio transmitter, acknowledgments and USB connection to Zigbee2MQTT |
| **2 · RX** | [WEMO-SPI-SLAVE.ino](WEMO-SPI-SLAVE/WEMO-SPI-SLAVE.ino) | Radio receiver, SPI slave and read-only USB diagnostics |

> [!WARNING]
> Use a fresh test network. V1 is experimental and has no Zigbee certification. It briefly overclocks the ESP8266 to 320 MHz. A missed message can matter, especially for leak alarms or heating controls. Keep independent protection in place.

## 1. Prepare the parts and software

- Two [LOLIN/WEMOS D1 mini boards](https://www.wemos.cc/en/latest/d1/d1_mini.html) with **ESP8266**, 4 MB flash and fitted headers. Check the chip label before ordering or flashing.
- Seven short jumper wires and two USB data cables. A charging-only cable can power a board but cannot upload a sketch or show diagnostics.
- [Arduino IDE](https://www.arduino.cc/en/software/) for flashing, and desktop Chrome or Edge for the USB console.
- A computer running Zigbee2MQTT and a reachable MQTT broker such as [Mosquitto](https://mosquitto.org/download/). The broker carries messages between Zigbee2MQTT and other software. Home Assistant is optional.
- One Zigbee device you can put into pairing mode. A plug or lamp makes it easy to test both directions.

[Download the repository](https://github.com/kaboom748/ESP8266-ZigBee/archive/refs/heads/main.zip), extract it and find `COORDINATOR_ZOH/ESP8266-ZOHv1/`. Keep both sketch folders intact, including each `src/` directory. Keep [Wemos-ZOH.html](Wemos-ZOH.html) on the computer where you will plug in the USB cable.

## 2. Flash one board at a time

Leave the jumper wires disconnected for this step. Stop any program using either port, including the Arduino Serial Monitor.

1. In Arduino IDE, open **File → Preferences** and add `https://arduino.esp8266.com/stable/package_esp8266com_index.json` under **Additional Boards Manager URLs**.
2. In **Boards Manager**, search for `esp8266` and install **esp8266 by ESP8266 Community**, version **3.1.2**. [ESP8266 installation guide](https://arduino-esp8266.readthedocs.io/en/3.1.2/installing.html)
3. Plug in board 1 alone. Open `WEMO-ZOH-Z2M/WEMO-ZOH-Z2M.ino`. Under **Tools**, select its port and the settings below. Click **Upload** and wait for completion.
4. Label board 1 and write down its port. Unplug it. Repeat with board 2 and `WEMO-SPI-SLAVE/WEMO-SPI-SLAVE.ino`. Confirm the same settings in the second sketch. Unplug board 2.

| Arduino IDE setting | Both boards |
| --- | --- |
| Board | `LOLIN(WEMOS) D1 R2 & mini` |
| CPU Frequency | `160 MHz` |
| MMU | `16KB cache + 48KB IRAM (IRAM)`, without a second heap |
| Flash Size | `4MB (FS:2MB OTA:~1019KB)` |
| Flash mode and frequency | DIO, 40 MHz (board defaults) |

Leave the IDE at 160 MHz. The firmware manages the temporary boost. The **500000 baud** setting belongs to the running firmware and Zigbee2MQTT. You can leave Arduino's upload speed at its default.

**Identify the ports again at the final USB sockets.** Windows shows them under **Device Manager → Ports (COM & LPT)**. Linux users can compare `ls -l /dev/serial/by-id/` before and after connecting each board. If the USB adapters look identical, use separate physical sockets and check `/dev/serial/by-path/`. The port number can change when you move a cable. With the boards still unwired, plug in board 1, note its port, then add board 2 and note the new port.

## 3. Wire the two boards

**Unplug both USB cables before connecting or moving wires.** Place the antennas at the top and USB connectors at the bottom. Use the **D labels** printed on the boards. The GPIO numbers in parentheses are for cross-checking.

| Board 1 · WEMO-ZOH-Z2M | Board 2 · WEMO-SPI-SLAVE | Purpose |
| --- | --- | --- |
| D5 (GPIO14) | D5 (GPIO14) | SPI clock, SCK |
| D6 (GPIO12) | D6 (GPIO12) | SPI data from board 2, MISO |
| D7 (GPIO13) | D7 (GPIO13) | SPI data from board 1, MOSI |
| **D1 (GPIO5)** | **D8 (GPIO15)** | Chip select, CS |
| D2 (GPIO4) | D2 (GPIO4) | Urgent acknowledgment request or block ready |
| **D0 (GPIO16)** | **D1 (GPIO5)** | Transmit active and SPI confirmation |
| G or GND | G or GND | Common ground |

5V - 5V if daisy-chain with 1 usb....

**Check the two different pin pairs first.** D0 on the board connected to Zigbee2MQTT goes to D1 on the receiver. D1 on the Zigbee2MQTT board goes to D8 on the receiver.

Power each board through its own USB connector. Leave the `5V` and `3V3` pins unconnected between boards. The GPIOs use 3.3 V logic. Keep the wires short and clear of the antennas.

## 4. Test the wiring

1. Power both boards. Leave Zigbee2MQTT stopped. Open the extracted **Wemos-ZOH.html** file in desktop Chrome or Edge. GitHub's source viewer only displays the file.
2. Choose **Maintenance · WEMO-ZOH-Z2M**. Click **Connect via USB**, choose board 1's port and wait for **Wemos status**. Board 2 needs only power for this test.
3. Open **Wiring**. If **Stop radio** appears, click it and confirm. Select **Test wiring**.
4. Look for **All 6 signals verified** and **SPI exchange passed**. Select a signal to trace its route. A dashed line marks the expected path. A white ring shows where the receiver detected the signal.
5. Check the ground wire separately. A shared USB ground can hide a missing jumper. Chip select D1 → D8 needs a successful SPI exchange for confirmation. If the check fails, disconnect both USB cables, correct the wiring and repeat the test.
6. Before the first network start, copy the 16 hexadecimal digits from **Overview → Wemos status → IEEE address** if you want to use the board's identity below. Click **Release port**.

![A successful wiring test with the transmitter on the left and receiver on the right](https://github.com/user-attachments/assets/57d2f462-65f1-4d63-89ad-0b2e1badcf5c)

## 5. Configure Zigbee2MQTT

### Host compatibility

Use a standalone Zigbee2MQTT installation with the [Zigbee on Host adapter](https://nerivec.github.io/zigbee-on-host/). Follow the [Windows](https://www.zigbee2mqtt.io/guide/installation/05_windows.html), [Linux](https://www.zigbee2mqtt.io/guide/installation/01_linux.html) or [Docker](https://www.zigbee2mqtt.io/guide/installation/02_docker.html) installation guide. Pause before starting the service to prepare its data folder.

The test system used Zigbee2MQTT **2.14.4**, zigbee-herdsman **11.3.0** and zigbee-on-host **0.3.4**. Zigbee2MQTT 2.14.4 accepts the `zoh` adapter. The test system also used local changes to the transmit queue, joining, routing, device recovery and link quality reporting. This folder includes the firmware and HTML console. The host changes are separate and are absent from this repository. A stock installation may behave differently, especially with sleeping devices and multiple routers.

### Optional identity for a new network

ZOH assigns the coordinator address on the host. To use board 1's own address, create `zoh_config.json` in the Zigbee2MQTT data directory **before the first network start**. Replace `YOUR_16_HEX_DIGITS` with the address from step 4. Keep the `0x` prefix and the quotation marks. Skip this file if you have not read the address yet. The other values match the radio retry settings used on the test system.

```json
{
  "eui64": "0xYOUR_16_HEX_DIGITS",
  "ccaBackoffAttempts": 4,
  "ccaRetries": 3,
  "enableCSMACA": true
}
```

If you already have a network, leave its identity and saved state alone. The host stores the network in `zoh.save`. Protect and back up the entire data directory while Zigbee2MQTT is stopped, including `configuration.yaml`, `database.db` and any `zoh_config.json`.

### First start on a standalone computer

Create `data/configuration.yaml` in the Zigbee2MQTT installation directory, or use the data directory selected by your installation. This example creates a **new** network with a broker running on the same computer. Set `port` to **board 1's actual port**. On Windows, for example, replace `/dev/ttyUSB0` with `COM4` if board 1 appears as COM4.

```yaml
version: 5
mqtt:
  server: mqtt://127.0.0.1:1883
  base_topic: zigbee2mqtt-wemos
  # user: your_mqtt_username
  # password: your_mqtt_password
serial:
  port: /dev/ttyUSB0
  adapter: zoh
  baudrate: 500000
  rtscts: false
advanced:
  adapter_concurrent: 1
  channel: 16
  pan_id: GENERATE
  ext_pan_id: GENERATE
  network_key: GENERATE
frontend:
  enabled: true
  host: 127.0.0.1
  port: 8080
```

- For a separate broker, enter its real address. If it requires a login, remove the two comment markers and supply your [MQTT credentials](https://www.zigbee2mqtt.io/guide/configuration/mqtt.html). Keep them private.
- If a configuration already exists, merge the four `serial` settings and `advanced.adapter_concurrent: 1` into their existing sections. Preserve your network values. Replacing them with `GENERATE` can force you to pair devices again.
- With Docker, pass board 1 through to the container. Use its **container** path in `serial.port`. Use a reachable broker address, set the frontend host inside the container to `0.0.0.0` and publish the UI to the local computer with `127.0.0.1:8080:8080`.
- Channel 16 was used on the test network. Choose the channel before pairing. Avoid changing it on a running ZOH network.

Start the MQTT broker. Check that the HTML page has released board 1, then start Zigbee2MQTT. From a source installation, run `pnpm start` in the Zigbee2MQTT directory. If you installed a service or container, start that instance instead. To stop a foreground session for maintenance, press **Ctrl+C** in its terminal. For a service or container, use its stop control. Closing the dashboard leaves Zigbee2MQTT running.

Look for **Serial port opened**, **Connected to MQTT server** and **Zigbee2MQTT started!** in the log. Open [http://127.0.0.1:8080](http://127.0.0.1:8080) on the host. This local dashboard manages Zigbee devices. The downloaded HTML file manages the Wemos radio.

### Home Assistant add-on

If the add-on rejects `zoh` or restores `zstack` after a restart, stop it. Set its **Serial** options to `{}` and save. In File Editor, open `/homeassistant/zigbee2mqtt/configuration.yaml` for the default setup. The add-on sees the same folder as `/config/zigbee2mqtt`. If you changed `data_path`, follow that location.

Merge the `serial` block above and `adapter_concurrent: 1` under `advanced`. Keep the existing MQTT and frontend settings. Restart the add-on and check the log. If the installed version still rejects ZOH, use standalone Zigbee2MQTT. Only one installation can own board 1. The [add-on settings](https://github.com/zigbee2mqtt/hassio-zigbee2mqtt/blob/master/zigbee2mqtt/config.json) and the Zigbee2MQTT configuration use different lists of accepted adapters.

## 6. Pair your first device

1. Place a spare device near the two boards. In the Zigbee2MQTT dashboard, click **Permit join (All)**. For a direct test, use the arrow beside it and choose the coordinator.
2. Put the device into pairing mode using its own instructions. If it runs on batteries, keep it awake as the manufacturer recommends until the interview finishes.
3. Wait for a successful interview in the log. Close joining and check that the device appears under **Devices**.
4. Turn a plug or lamp on, wait for its state to update, then turn it off. For a sensor, trigger a normal test and confirm both the event and the return to normal. A device can stay in the list even if it has lost its connection.

For a mesh test, pair a mains-powered router first. Then pair the next device near that router. The [join menu](https://www.zigbee2mqtt.io/guide/usage/pairing_devices.html) can target a router, but the device may choose another parent later. After removing a router, allow sleeping devices time to wake and find a new route. Check for a fresh event before trusting the map.

## 7. Watch live traffic

Leave Zigbee2MQTT running on **board 1**. Plug **board 2** into a USB data port on the computer running the browser. The browser can be on a different computer from Zigbee2MQTT.

1. Open the local [Wemos-ZOH.html](Wemos-ZOH.html) file. Select **Diagnostics · WEMO-SPI-SLAVE**.
2. Click **Connect via USB** and pick **board 2**. The page uses 500000 baud, 8N1, with no hardware flow control. Reports appear automatically. Some USB drivers briefly reset a board when opening its port.
3. On **Overview**, look for a recent **Last update** and active SPI. Operate your test device and watch **Frames received**. Check Zigbee2MQTT for the corresponding device event.
4. Click **Close diagnostics** when done. Keep the receiver powered.

| Reading | How to interpret it |
| --- | --- |
| **Last RX LQI** | Relative quality of the most recent accepted frame, from 1 to 255. A dash or raw zero means unavailable. On a routed message, this measures the last radio hop to the coordinator. |
| **Listening time · 1 min** | Estimated time spent listening. Short gaps occur while the receiver handles other work. |
| **Radio FCS errors** | Received frames that failed the integrity check. Watch the change during a controlled test. |
| **Rejected SPI blocks** | The receiver rejected a diagnostic block from the master. Check the wiring if this keeps increasing. |
| **Dropped reports** or **Reports missed by PC** | Gaps in diagnostic reporting. These counters cannot tell you how many Zigbee messages were lost. |

**Log** shows console events. **Zigbee2MQTT** provides a serial configuration snippet. Add `adapter_concurrent: 1` under `advanced` separately.

## 8. Change radio settings

Close diagnostics, stop Zigbee2MQTT and switch to **Maintenance · WEMO-ZOH-Z2M** on **board 1**. Keep both boards powered. Click **Stop radio** and confirm if the radio is active.

- **Wiring → Test wiring** repeats the check in step 4.
- **Survey → Scan channels** compares activity on channels 11–26. The readings are relative. A suggested channel is advisory and the scan leaves the current channel unchanged.
- **Overview → Radio settings** lets you change the channel, receive gain, RF path and decoding mode. Leave the defaults for your first test. **Apply** changes RAM. **Save to flash** keeps the settings after a reboot. ZOH sets its network channel when it reconnects.

Click **Release port** before starting Zigbee2MQTT again. To watch the network, reconnect the page to **board 2** in **Diagnostics** mode.

## Troubleshooting

| Symptom | First checks |
| --- | --- |
| No USB port appears | Try a known data cable. Check the USB serial driver and close any serial monitor. Identify the boards one at a time. |
| Port busy or access denied | Close the Arduino Serial Monitor and any other program using that port. In Maintenance, click **Release port**. Confirm the port belongs to board 1. |
| Dashboard opens but nothing pairs | Check power on board 2 and run the wiring test. The boards can start in either order. The master retries the link while the host requests radio operation. Frames missed during the outage are lost. The browser or host can be connected while SPI is down. |
| No valid reports after four seconds | Confirm **Diagnostics** is on board 2 with the receiver firmware. Check the data cable, then SPI. Values from board 1 can be stale when SPI is inactive. |
| Repeated busy errors or timeouts | Confirm `adapter_concurrent: 1`. V1 handles one outgoing frame at a time. Stagger reads, avoid bulk polling and test one nearby device. Retries cannot recover every missed frame. |
| LQI is missing, RSSI shows −128 or TX power looks wrong | Wait for fresh traffic. RSSI −128 means no calibrated measurement. V1 uses fixed maximum radio drive. Leave `transmit_power` unset. A reported dBm value does not establish actual output power. |
| USB was unplugged | Restore both power supplies and recheck board 1's port. Restart Zigbee2MQTT if it did not reconnect. Host restart behavior depends on how you installed it. |

## Firmware files and checksums

To rebuild V1 in Arduino IDE, use the complete sketch folders from step 2. The precompiled images are under each sketch's `build/esp8266.esp8266.d1_mini/` directory. Use the image for the correct board. The `.elf` and `.map` files are build information.

| Board | Precompiled image | SHA-256 |
| --- | --- | --- |
| 1 | [WEMO-ZOH-Z2M.ino.bin](WEMO-ZOH-Z2M/build/esp8266.esp8266.d1_mini/WEMO-ZOH-Z2M.ino.bin) | `7ebae0c4f293452e1f93b8c0e164b1575381a8a0f9b3b82708b904a03f507fd3` |
| 2 | [WEMO-SPI-SLAVE.ino.bin](WEMO-SPI-SLAVE/build/esp8266.esp8266.d1_mini/WEMO-SPI-SLAVE.ino.bin) | `428245cfd0385e6dc6005aaa6d03af5d60330e0fa8d20ccda82dd0196032e434` |

[Project overview](../README.md) · [Zigbee2MQTT configuration](https://www.zigbee2mqtt.io/guide/configuration/) · [License](../../LICENSE)
