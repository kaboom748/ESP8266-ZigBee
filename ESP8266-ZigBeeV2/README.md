<img width="1608" height="250" alt="Capture d’écran 2026-12-24 043404" src="https://github.com/user-attachments/assets/9794e813-3ab4-4cda-95cc-38189ba8ec2f" />
<img width="1197" height="186" alt="Capture d’écran 2026-12-24 100346" src="https://github.com/user-attachments/assets/3a8dde12-a6b7-4587-a21b-f5b5a2c91da7" />
<img width="668" height="822" alt="Capture d’écran 2026-12-24 105300" src="https://github.com/user-attachments/assets/cf9aad35-3980-4add-a6e9-2ed508fb5f8c" />
Temporary workaround without modifying the code
Remove the device normally from Zigbee2MQTT if it is still listed.
In Radio154, click Stop automatic polling if necessary.
Click Forget locally.
Enable automatic polling BEFORE pairing the device again.


"The WEMOS D1 with 4 MB of flash has been tested. Both ESP-01 variants (1 MB and 512 KB) should work in theory, but I believe some code modifications would be needed to support them. Unfortunately, I don't have time to look into that at the moment."

   
# ESP8266-ZigBee

**Radio154 0.3.20 · Web Serial UI 1 · Experimental**

Turn a Wemos D1 mini into a Zigbee router or a simulated temperature and humidity sensor using the ESP8266’s built-in 2.4 GHz radio. The same firmware can discover networks, capture packets and inspect raw radio samples. No external IEEE 802.15.4 transceiver or antenna modification is required.

[Flash the board](#flash-the-board) · [Join a network](#join-a-network) · [Run a router](#run-a-router) · [Send a sensor report](#send-a-sensor-report) · [Troubleshooting](#troubleshooting) · [Release notes](#release-notes)

> [!TIP]
> **Already running 0.3.20?** If the old page shows `Invalid or missing device status`, click **Close port** and open the [updated console](Radio154/Radio154-0.3.20.html) from this release. Check for **0.3.20 UI 1** in the browser tab title. This fix requires no firmware upload, flash erase or new pairing.

> [!WARNING]
> Keep the Arduino CPU setting at **160 MHz**. The supplied sketch temporarily runs the CPU at **320 MHz** during Zigbee operations and selected radio tests. This exceeds the rated clock. Use a dedicated board and test network. Radio154 is experimental and has no formal Zigbee certification. Keep simulated data out of live automations and use independent protection for real leak detection.

## What you can do

| Console mode | Use it to |
| --- | --- |
| **Zigbee Device → Router** | Join through a coordinator or another router, forward traffic, buffer messages for sleeping children and admit another router. Inspect children, neighbors and routes. |
| **Zigbee Device → End Device** | Emulate a Xiaomi WSDCGQ01LM, answer interview requests and send simulated temperature, humidity and battery readings on demand or on a schedule. |
| **Network Scanner** | Survey channels 11–26, listen passively or request beacons. Compare network IDs, parent addresses, admission status and available capacity. |
| **Packet Sniffer** | Capture frames on a selected channel, inspect packets and export a PCAP for Wireshark. |
| **Radio bench** | Compare channel activity, inspect I/Q samples, run transmit and acknowledgment tests and export measurements. |

Choose one Zigbee role per board. A separate coordinator forms the network and controls admission. Zigbee2MQTT users keep their existing coordinator. The USB port connects to the Radio154 console. The Wemos cannot act as a Zigbee2MQTT coordinator adapter. Once configured, the board can run from power alone.

## Flash the board

Use a **LOLIN/WEMOS D1 mini with an ESP8266EX, 4 MB of flash and a 26 MHz crystal**, a USB data cable and a computer with desktop Chrome or Edge. Extract the entire release before opening any files. Choose **one** installation method.

### Option A — Arduino IDE

1. In **File → Preferences**, add the ESP8266 package index to **Additional Boards Manager URLs** if needed. Keep any existing entries.

   ```text
   https://arduino.esp8266.com/stable/package_esp8266com_index.json
   ```

2. In **Boards Manager**, install **esp8266 by ESP8266 Community** version **3.1.2**.
3. Open [Radio154/Radio154.ino](Radio154/Radio154.ino). Keep the [src folder](Radio154/src/) beside the sketch. The standalone sketch includes the radio driver, receiver and Zigbee code. No additional Arduino library is required.
4. Select the following settings under **Tools**.

| Setting | Tested value |
| --- | --- |
| Board | `LOLIN(WEMOS) D1 R2 & mini` |
| CPU Frequency | `160 MHz` |
| MMU | `16KB cache + 48KB IRAM (IRAM)` without a second heap |
| Flash Size | `4MB (FS:2MB OTA:~1019KB)` |
| Erase Flash | `Only Sketch` |
| Upload Speed | `115200` |
| Port | The USB serial port of your D1 mini |

Click **Verify**. Close Serial Monitor and any browser tab holding the port. Click **Upload** and wait for the board to restart.

### Option B — Prebuilt firmware

For the same D1 mini and flash layout, use the [prebuilt image](firmware/Radio154-0.3.20.bin). Close the serial port in other applications. From the extracted release directory, run the following command with **esptool 3.0** installed in your Python environment. Replace `COM7` with your board’s port.

```sh
python -m esptool --chip esp8266 --port COM7 --baud 115200 write_flash 0x0 firmware/Radio154-0.3.20.bin
```

The image starts at offset `0x0`. Wait for the upload and verification to finish. The [SHA-256 manifest](SHA256SUMS.txt) includes the image checksum.

**Updating a paired board?** Keep the same flash layout and use **Only Sketch**. A full-chip erase removes the saved role, network credentials and settings. A new board needs no earlier release or EEPROM preparation.

## Open the console

1. Close Serial Monitor. Open the local [Radio154-0.3.20.html](Radio154/Radio154-0.3.20.html) in desktop Chrome or Edge. If you downloaded the console separately, open `Radio154-0.3.20-ui1.html`.
2. Select **Connect USB**, choose the D1 mini and allow access. The console uses Web Serial at 115200 baud.
3. Open **Zigbee Device → Refresh status**. A blank board should show **End Device**, **Unpaired** and **Saved on board → No**. If it already shows **Authorized**, check the saved role before changing anything.

If the browser blocks Web Serial for local files, open a terminal in the `Radio154` folder and run `python -m http.server 8000 --bind 127.0.0.1`. Open [the local console](http://127.0.0.1:8000/Radio154-0.3.20.html) in that browser.

**Quick check without pairing.** On an unpaired board, open **Network Scanner → Survey energy**. A completed survey shows channel activity across channels 11–26. This checks the serial connection and receiver without transmitting.

## Join a network

Use a test network you administer. Radio154 supports centralized commissioning with the legacy Home Automation joining key and a Trust Center link-key update. Install-code-only networks are outside this release’s scope. Scanning and passive capture work without joining.

1. In **Zigbee Device**, choose **Router** or **End Device** before pairing.
2. On the coordinator, briefly enable joining for the intended parent. In Zigbee2MQTT, use **Permit join**. Keep the window short.
3. In **Network Scanner**, choose **Active · request beacons**. If you know the channel, set **First channel** and **Last channel** to it. Otherwise scan channels 11–26. Click **Request beacons**.
4. Return to **Zigbee Device → Choose a Zigbee parent**. Select the network under **Scanned networks**. Check the extended PAN ID and choose **Parent address**. Select `0x0000` for the coordinator or the intended router’s current short address.
5. Click **Check network**. Look for **Open** and available capacity for the selected role. This check leaves the board unpaired.
6. Click **Join as router** or **Pair device** once. Wait for **Authorized**, then close joining on the coordinator. A router should also show **Running**. For an end device, enable [automatic polling](#send-a-sensor-report) so it can answer the coordinator’s interview.

**Connected** describes the USB link. **Open** describes the parent’s admission window. **Authorized** confirms that the board completed the Trust Center exchange. A temporary address or a cached device entry alone cannot confirm that exchange.

## Run a router

The router reports **KaBoOm748 Router** as its model and **ESP8266** as its manufacturer. Keep it powered. Closing the console leaves routing active. On restart, an authorized router resumes unless you previously stopped routing or the board reports an error.

If the router misses a channel change, it can search channels 11–26 for the saved network. During recovery the console may show **Searching** or **Verifying**. Give it time to confirm the network before trying to pair again.

### Add a second device through the Wemos

1. Note the Wemos **Device address**. After commissioning a new router, close and reopen joining for that router on the coordinator. The Wemos may have missed the original permission while it was joining.
2. Use **Refresh status** on the Wemos. Wait for **Running** and an open admission window before starting the child.
3. Start pairing on the child. For a second Wemos, follow [Join a network](#join-a-network) on that board and choose the first Wemos as its parent. Close joining after the attempt.
4. On the first Wemos, select **Refresh tables**. Look for a sleeping sensor’s IEEE address under **Children**. A joining router temporarily occupies a child slot and moves to **Neighbors** after authenticated traffic confirms its identity.
5. Verify a fresh measurement or a successful read at the coordinator. A network map can lag behind a parent change. The router selected during commissioning does not fix the path of every later packet.

The firmware allocates **32 child slots**, 16 neighbors, 32 routes and 16 queued frames shared across children, with at most four frames per child. Only one downstream router can be joining at a time. These are memory limits. The largest physical test used **two simultaneous sleepy children** on one Wemos.

## Send a sensor report

The endpoint advertises `LUMI` / `lumi.sensor_ht` and retains the board’s own IEEE address. Zigbee2MQTT can display it as a Xiaomi **WSDCGQ01LM**. All readings are simulated. You can run this example without wiring a sensor.

1. Under **Autonomous endpoint**, leave the defaults at `1000` ms for **Poll interval** and `60` s for **Report interval**. Click **Enable automatic polling**. If you edited the intervals, **Save and enable** applies them and starts polling. Use **Save intervals** to change the schedule while it runs.
2. Under **Virtual sensor**, enter `23.50` °C, `45` % RH and `80` % battery. The voltage should update to `2970` mV. Click **Save readings**.
3. Click **Send report**. Check **Exposes** in Zigbee2MQTT for the new measurements. The board’s complete-set counter only confirms delivery to the parent.
4. Select **Close port** and leave the board powered. With the example settings, it polls its parent every second and sends a report about once per minute. The board restores the readings, intervals and enabled state after a restart.

Polling retrieves pending messages. Reporting sends measurements. Set the report interval to `0` to keep polling while sending reports only on demand. Valid poll intervals are 500–60,000 ms. Periodic reports accept 10–65,535 s.

## Use the radio tools

The tools share the radio with Zigbee. **Stop routing** can interrupt service to children. **Stop automatic polling** can eventually cause a parent to expire the endpoint. Both stop settings persist across resets. Use a spare board for long captures.

- **Network Scanner** — Use **Passive · listen only** to observe traffic without sending beacon requests. Use **Survey energy** to compare channels before choosing one.
- **Packet Sniffer** — Select the channel and click **Start capture**. Click **Stop**, then **Export PCAP**. Radio154 listens in windows and can miss frames. Treat captures as private network data.
- **Radio bench** — Use **Capture → Fetch I/Q** to inspect a sample block. Save a dump for offline review with **Open dump**.

Afterward, return to **Zigbee Device**, select **Start routing** or **Enable automatic polling** and verify the status.

### Change roles or move to another network

Move dependent children first. Keep routing or polling active while removing the board normally from its coordinator. Confirm the departure. If the board still holds the old association, use **Forget locally**. This clears local membership only. It cannot remove entries from a coordinator or former parent. Select the new role and repeat the join procedure.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| USB port missing or busy | Use a USB data cable. Close Serial Monitor and other tabs holding the port. Only one application can own it at a time. |
| **Invalid or missing device status** on a 0.3.20 router | Open the **UI 1** console, reconnect and select **Refresh status**, then **Refresh tables**. Keep the pairing intact. |
| Router missing from a scan | Check **Running**, scan the same channel in active mode and try several passes. A router can answer beacons even while joining is closed. |
| **Incomplete** or **Partial** | Check the selected parent’s child table. For an eligible end device with a saved partial association, use **Retry authorization** if offered. Check **Latest child join → Refresh child join** on a Wemos parent for polls, key delivery and descriptor activity. |
| Device listed but interview fails | Check that the child is awake or polling. Let an ongoing interview finish before starting another one. Compare the IEEE address with the active child entry and verify fresh traffic. |
| **Authorized** but **Stopped** | Check whether routing was manually stopped. If there is a flash warning, verify the 4 MB / 2 MB layout and journal status before trying **Start routing**. |
| Storage error at boot | Radio154 uses a dedicated flash journal. A blank journal starts unpaired. An unreadable or inconsistent journal can block Zigbee operation. Preserve the flash contents while diagnosing. |
| Early requests time out after reset | Allow time for recovery and retry the read before removing the device. The bench observed temporary timeouts after a hardware reset. |

## Release notes

### 0.3.20 and UI 1

- **Router admission.** A Wemos router can now admit a second router when it has capacity. The new neighbor appears after authenticated traffic. This makes it possible to commission two Wemos routers in sequence.
- **Console fix.** The original 0.3.20 page could show **Unknown** for a working router because it rejected valid status and table replies containing five beacon counters. UI 1 recognizes `bReq`, `bTx`, `bBusy`, `bHeld` and `bLater` together and still rejects malformed replies. The firmware binary is unchanged.

### Highlights since the 0.2.10 sensor release

| Version | Features and fixes |
| --- | --- |
| 0.3.19 | End devices reply to descriptor and supported attribute reads from other authenticated network devices. Automatic reports still go to the coordinator. |
| 0.3.17–0.3.18 | Shorter beacon response delay, acknowledgment requests for unicast discovery replies and priority for pending child polls over scheduled router traffic. |
| 0.3.14–0.3.16 | Added **Latest child join** diagnostics, retained confirmed Trust Center refusals and fixed permit renewal when a transaction number is reused. |
| 0.3.12–0.3.13 | Added bounded retries for unanswered authorization exchanges and manual recovery for eligible partial endpoint joins. |
| 0.3.8–0.3.11 | Added paginated neighbor and route tables for Zigbee2MQTT, improved handling of stale child entries and introduced the **KaBoOm748 Router** identity. |
| Earlier 0.3.x | Added router mode alongside the virtual sensor, autonomous operation, saved settings, channel recovery and flash journal recovery. |

## What was tested

The final 0.3.20 test used an isolated network on channel 25. The diagram shows which parent served each device during the two leak tests.

```mermaid
flowchart TD
    C6["ESP32-C6 coordinator"] --> W["ESP8266 router"]
    C6 --> C5["ESP32-C5 reference router"]
    W --> E["ESP8266 virtual sensor"]
    W --> T2["Tuya TS0207 · Zone 2"]
    C5 --> T1["Tuya TS0207 · Zone 1"]
```

With joining closed, each detector was tested separately. The coordinator received one alarm and one clear for the correct zone each time. The other zone stayed dry. One detector needed several attempts to join the intended router. Simultaneous leaks and two Tuya detectors on the same Wemos were not tested.

In a separate test, a second Wemos router joined through the first and served a TS0207. The coordinator received both the alarm and the return to dry. A native ESP32-C5 also joined through a Wemos after a longer scan and a lower link-quality threshold on the C5. The [validation report](development/Radio154/VALIDATION.md) covers 11 commissioning scenarios across versions 0.3.18–0.3.20, including failed attempts and post-reset recovery. Sustained operation with 32 children remains unverified.

## How it works

Radio154 drives the ESP8266 Wi-Fi baseband directly to transmit and receive 2.4 GHz IEEE 802.15.4 O-QPSK frames at 250 kbit/s. It generates the transmit waveform in software. On receive, an [Xtensa assembly loop](Radio154/src/Stream154.S) processes I/Q samples as they arrive so the board can respond without a round trip over USB. Conventional Wi-Fi networking is unavailable while Radio154 controls the radio.

For development, see the [library and tests](development/Radio154/), [router implementation](development/Radio154/ROUTER.md), [end device guide](development/Radio154/ZIGBEE.md) and [capture guide](development/Radio154/CAPTURE.md). The standalone sketch enables the experimental clock profile. The development library leaves it disabled by default.

## Credits and license

**[kaboom748](https://github.com/kaboom748)** developed Radio154 and the Web Serial console. Parts of the Zigbee commissioning and interview implementation were adapted from [Danilo Campos’s esp32s3-zigbee-sdr](https://github.com/daniloc/esp32s3-zigbee-sdr/tree/c87432a5798fa311e536ee1fff9355253b175e5c).

Radio154 is licensed under [GPL-3.0-or-later](LICENSE). The adapted portions retain their [MIT notice](LICENSE-daniloc.txt).
