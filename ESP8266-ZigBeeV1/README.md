# ESP8266-ZigBee

**A Wemos D1 mini can join a Zigbee network using only its built-in Wi-Fi radio.**

Radio154 turns an unmodified ESP8266EX into an experimental, bidirectional **IEEE 802.15.4** radio. It can discover nearby Zigbee networks, join one as an end device, answer a coordinator's interview and send sensor reports to Zigbee2MQTT. No external 802.15.4 transceiver, second microcontroller or antenna modification is needed on the Wemos.

The demo emulates a Xiaomi temperature and humidity sensor. **The readings are simulated. The packets travel over the air.** You can change a value in a local HTML page, send it from the ESP8266 and watch it change in Zigbee2MQTT.

[Download ZIP](https://github.com/kaboom748/ESP8266-ZigBee/archive/refs/heads/main.zip) · [Arduino setup](#arduino-ide-setup) · [Web Serial](#connect-the-html-console) · [Scan](#find-your-network) · [Pair](#pair-the-esp8266) · [Send a report](#send-a-sensor-report) · [Troubleshooting](#troubleshooting)

> [!WARNING]
> The ESP8266EX is rated for a maximum CPU frequency of **160 MHz**. The supplied sketch briefly runs at **320 MHz** during Zigbee operations and selected receiver tests. This is experimental overclocking. Stability, thermal margins and RF compliance have not been established. Use a dedicated test board and a network you administer. Keep simulated values out of live automations.

![Zigbee2MQTT recognizes the Espressif end device as a Xiaomi WSDCGQ01LM after the interview](https://github.com/user-attachments/assets/cdfcaa36-1a4e-4e4e-8cb0-1f0bfb760f12)

*The IEEE address belongs to the ESP8266. The Zigbee model is the emulated sensor. The screenshots show the original bench tests, so firmware revisions and addresses may vary.*

## How a Wi-Fi chip speaks Zigbee

The [ESP8266EX datasheet](https://documentation.espressif.com/0a-esp8266ex_datasheet_en.pdf) describes a 2.4 GHz 802.11 b/g/n radio. The chip has no native IEEE 802.15.4 controller. Sharing the same frequency band gets the signal to the antenna, but the chip still needs to generate and recognize an entirely different waveform.

Radio154 takes direct control of the Wi-Fi baseband. The ESP8266 handles the timing and the radio protocol locally. USB carries commands and results between the board and the browser.

- **Transmit.** The firmware maps each four-bit symbol to a 32-chip spreading sequence, generates the half-sine O-QPSK waveform and feeds the in-phase and quadrature (I/Q) values into the radio through its internal peripheral bus.
- **Receive.** The firmware uses the radio's I/Q estimator to recover samples, detects the preamble and start of frame, matches chip sequences to symbols and checks the frame check sequence (FCS).
- **Respond.** A time-critical receiver written in [Xtensa LX106 assembly](ESP8266-ZigBeeV1/ESP8266v1/src/Stream154.S) processes the previous sample while the estimator integrates the next one. This lets the board acknowledge selected frames without waiting for the browser.

**The hard part is keeping up with the signal.** At 250 kbit/s, a maximum-length packet occupies **4.256 ms** on air, including its six bytes of PHY overhead. The raw capture buffer holds 8,192 I/Q pairs, just **204.8 µs** at 40 million pairs per second. A full packet lasts almost **21 times** as long.

The buffered receiver uses the estimator at 2 million pairs per second to fit **4.480 ms** into 8,960 pairs. The streaming receiver goes further by decoding during reception. At 320 MHz it has **160 CPU cycles per chip**. That timing budget is what makes two-way communication on this Wi-Fi hardware particularly challenging.

## What you need

| Component | Tested setup |
| --- | --- |
| Board | LOLIN/WEMOS D1 mini, ESP8266EX, 4 MB flash, 26 MHz crystal |
| USB | A data-capable USB cable and an available serial port |
| Firmware tools | Arduino IDE and ESP8266 Arduino Core **3.1.2** |
| Browser | Desktop Chrome or Edge with [Web Serial](https://developer.mozilla.org/en-US/docs/Web/API/Web_Serial_API) |
| For pairing | A separate Zigbee coordinator and a compatible test network. This guide uses Zigbee2MQTT. |

Scanning and passive capture work without joining a network. For the end-device demo, the coordinator must support centralized commissioning with the legacy Home Automation joining key and a Trust Center link-key update. An install-code-only network is outside the scope of this firmware.

## Arduino IDE setup

### Get the sketch

Download the repository with **Code → Download ZIP** and extract it. Keep the folder names and the complete `src` directory together.

| File in this repository | Purpose |
| --- | --- |
| [ESP8266-ZigBeeV1/ESP8266v1/ESP8266v1.ino](ESP8266-ZigBeeV1/ESP8266v1/ESP8266v1.ino) | Open this sketch in Arduino IDE |
| [ESP8266-ZigBeeV1/ESP8266v1/src/](ESP8266-ZigBeeV1/ESP8266v1/src/) | Radio driver, assembly receiver, Zigbee endpoint and serial protocol |
| [ESP8266-ZigBeeV1/Radio154-0.2.10.html](ESP8266-ZigBeeV1/Radio154-0.2.10.html) | Open this local file in your browser after uploading |

The sketch is self-contained. No additional Arduino library or external Zigbee stack is required.

### Install the board package

1. Open **File → Preferences** in Arduino IDE.
2. Add the following address to **Additional Boards Manager URLs**. Keep any URLs you already use.

   ```text
   https://arduino.esp8266.com/stable/package_esp8266com_index.json
   ```

3. Open **Boards Manager**, search for `esp8266` and install **esp8266 by ESP8266 Community**, version **3.1.2**.
4. Open `ESP8266v1.ino`. Under **Tools**, select the following settings.

| Arduino IDE setting | Value |
| --- | --- |
| Board | `LOLIN(WEMOS) D1 R2 & mini` |
| CPU Frequency | `160 MHz` |
| MMU | `16KB cache + 48KB IRAM (IRAM)` |
| Flash Size | `4MB (FS:2MB OTA:~1019KB)` |
| Erase Flash | `Only Sketch` |
| Upload Speed | `115200` |
| Port | The USB serial port of your D1 mini |

Choose the **IRAM** option without a second heap. The receiver needs this instruction memory layout. The saved Zigbee association depends on the 4 MB / 2 MB flash layout. Keep **Only Sketch** when updating a paired board.

### Compile and upload

1. Close any program using the board's serial port. If Radio154 is open, click **Close port**.
2. Click **Verify**, then **Upload**.
3. Wait for the upload to finish. Close Arduino **Serial Monitor** and **Serial Plotter** before connecting from the browser.

> [!IMPORTANT]
> Leave the Arduino CPU setting at **160 MHz**. The sketch already enables `RADIO154_CLOCK_LAB` in [ClockLab.h](ESP8266-ZigBeeV1/ESP8266v1/src/ClockLab.h). The firmware controls the temporary boost. To exclude overclocking, comment out `#define RADIO154_CLOCK_LAB 1` and rebuild. Standard scanning and capture remain available. Zigbee pairing and boosted reception require the experimental build.

[ESP8266 Arduino Core 3.1.2 installation guide](https://arduino-esp8266.readthedocs.io/en/3.1.2/installing.html)

## Connect the HTML console

1. On your computer, open the extracted **Radio154-0.2.10.html** in Chrome or Edge. It sits one directory above the sketch folder. The GitHub source preview cannot open the serial port.
2. Click **Connect USB**. In the browser's device picker, select the **D1 mini** and confirm. Leave your coordinator connected to Zigbee2MQTT.
3. The board may reset when the port opens. Wait for **Connected** and a **Board ready** message. The page handles the 115200-baud connection automatically.

The page runs locally. It needs no Wi-Fi credentials or Internet connection once downloaded. Use **Close port** before changing firmware or opening a serial terminal.

<details>
<summary>If the browser blocks Web Serial from a local file</summary>

Open a terminal in `ESP8266-ZigBeeV1`, the directory containing the HTML file. If Python 3 is installed, run the following command.

```sh
python -m http.server 8000 --bind 127.0.0.1
```

On Windows you can use `py -m http.server 8000 --bind 127.0.0.1`. Open [the local console](http://127.0.0.1:8000/Radio154-0.2.10.html) in Chrome or Edge and click **Connect USB**. Stop the server with **Ctrl+C** when finished.

</details>

## Find your network

**Start in Network Scanner.** For a first test, place the D1 mini near the coordinator. You can discover the network while joining is closed, then open it briefly just before pairing.

1. Select **Network Scanner** and find **Network discovery**.
2. Change **Discovery mode** from **Passive · listen only** to **Active · request beacons**. The button changes from **Scan channels** to **Request beacons**.
3. If you know the Zigbee channel, set **First channel** and **Last channel** to that same number. Otherwise scan **11** through **26**. Start with **Passes** set to **1** and **Window (ms)** set to **250**.
4. Click **Request beacons** and wait for the scan to finish.
5. In **Zigbee networks**, identify your network by **Ch**, **PAN ID** and **Extended PAN ID**. Look for **Coordinator 0x0000** in the **Parent** column.

An active scan transmits an IEEE 802.15.4 Beacon Request on each clear channel and listens for replies. Many Zigbee networks stay quiet until asked. The scan lists one row per responding parent and restores the previous channel when finished. It does not join a network.

For example, if Zigbee2MQTT uses **channel 11**, set both channel selectors to **11**. After the scan, the frequency at the top of the page may change back. Use the channel and identifiers in the **Zigbee networks** row when pairing.

| Scanner result | What it tells you |
| --- | --- |
| Same PAN IDs on multiple rows | The coordinator and routers can advertise the same network. Each may have a different joining policy. |
| **Joining → Open** and **End-device capacity → Available** | This parent advertises room for a new child. The Trust Center still decides admission. |
| **Closed** | The network is visible. Enable joining on the intended parent before pairing. |
| **Observed sources** | Addresses heard during the scan. Sleeping devices may be absent. |

## Pair the ESP8266

### Allow joining on the coordinator

1. In [Zigbee2MQTT](https://www.zigbee2mqtt.io/guide/usage/pairing_devices.html), open the dropdown beside **Permit join (All)**.
2. Select **Coordinator** and enable joining. Confirm that the countdown is running. Use the shortest practical joining window.
3. Return to Radio154. If you scanned while joining was closed, **Check network** in the next step will request fresh beacons. You can also repeat **Request beacons** on the known channel.

### Select the parent and join

1. Open **Zigbee Device**. Under **Choose a Zigbee parent**, change **Scanned networks** from **Manual entry** to the network you found.
2. Verify the automatically filled **Channel**, **PAN ID** and **Extended PAN ID**. Set **Parent address** to **Coordinator 0x0000**.
3. Click **Check network**. Allow up to 10 seconds. Look for **Pairing stage → Open**. This step checks the selected parent's beacon without associating or saving anything.
4. Click **Pair device** once. Allow up to 45 seconds and keep the USB connection open. The ESP8266 checks the parent again, associates, receives its network credentials and completes the Trust Center exchange.
5. Look for **Authorized**, a **Device address** and **Saved on board → Yes**. Click **Start polling** under **Poll the parent** right away.
6. Match the **EUI-64** shown in Radio154 to the IEEE address in Zigbee2MQTT. Close **Permit join** as soon as the expected device has joined.

> [!TIP]
> Keep **Zigbee Device** visible during the interview. Open Zigbee2MQTT in a **second visible window** so the browser does not hide Radio154. Polling stops when you switch away from the device panel, hide the page or disconnect.

The board behaves like a sleepy end device. Its parent holds messages until the board polls. **Poll once** makes one request. **Start polling** schedules another poll one second after each reply. An increasing **Endpoint reads** count means the coordinator has requested endpoint data. A device entry or a short address alone does not prove that authorization or the interview finished.

<details>
<summary>Entering a coordinator manually</summary>

Choose **Manual entry** and enter the channel in decimal, the PAN ID as four hexadecimal digits and the Extended PAN ID as sixteen hexadecimal digits. Omit the `0x` prefixes. Leave **Parent address** at **Coordinator 0x0000**. The Extended PAN ID identifies the network and the EUI-64 identifies the board. Neither field takes a network key.

</details>

### Optional router parent

To join through a router, permit joining through that router in Zigbee2MQTT, run **Request beacons** again and select the matching **Router 0x…** under **Parent address**. Repeat **Check network** and **Pair device**. The router handles the local radio link. The coordinator's Trust Center still authorizes the end device.

![Radio154 Zigbee Device showing an authorized ESP8266, saved association and virtual sensor controls](https://github.com/user-attachments/assets/8431baf4-066d-4fe2-a705-b66ad3a53985)

*This capture shows a router as the parent. For a direct join, the status line should show Coordinator 0x0000.*

## Send a sensor report

After the interview, Zigbee2MQTT should recognize the **[Xiaomi WSDCGQ01LM](https://www.zigbee2mqtt.io/devices/WSDCGQ01LM.html)** profile through its built-in converter. The Basic cluster reports manufacturer `LUMI` and model `lumi.sensor_ht`. The ESP8266 retains its own IEEE address.

1. In **Zigbee Device → Virtual sensor**, leave the defaults for the first test or edit the readings.
2. If you changed a value, click **Apply readings**. This updates the values in RAM. Check **On board** before sending.
3. Click **Send report**. In Zigbee2MQTT, open **Devices → your device → Exposes**.
4. For a second test, change the temperature to **23.75 °C**, apply it and send again. Verify that the new value appears in **Exposes**.

| Exposure | Default | What the ESP8266 sends |
| --- | ---: | --- |
| Temperature | 22.50 °C | Temperature Measurement cluster `0x0402` |
| Humidity | 48.00% RH | Relative Humidity Measurement cluster `0x0405` |
| Voltage | 2970 mV | Xiaomi battery field in Basic cluster attribute `0xFF01` |
| Battery | 80% | Zigbee2MQTT calculates this from the reported voltage |

**Three radio reports produce four readings.** Editing **Battery (%)** updates **Voltage (mV)** and vice versa. The simulated cell maps 2850–3000 mV to 0–100%. The **complete sets** counter advances when the parent acknowledges all three reports. Verify the values in Zigbee2MQTT to confirm delivery to the application.

<img src="https://github.com/user-attachments/assets/c87bb1b0-b9be-44eb-a194-13c00fecaaf4" width="540" alt="Zigbee2MQTT Exposes showing battery at 80%, temperature at 22.5 degrees Celsius, humidity at 48% and voltage at 2970 mV">

*These are the readings received during the test. Link quality comes from the radio link and will vary.*

### After a restart

Reconnect with **Connect USB**, select **Zigbee Device**, click **Refresh status** and resume **Start polling**. The association is stored in flash. Simulated readings return to their defaults. Polling services incoming requests and does not send periodic sensor reports.

The firmware requests a four-minute child timeout. The parent can forget an inactive child even while **Saved on board** still says **Yes**. Verify the connection with a fresh report or an interview. To intentionally change networks or parents, remove the old device in Zigbee2MQTT, then use **Forget locally** on the board. That button clears the board's record only.

## Packet Sniffer and Radio bench

### Capture a channel

1. Open **Packet Sniffer** and select the network's **Channel**. Begin with **160 MHz · standard** and leave the default receive window.
2. Click **One window** for a short sample or **Start capture** for repeated windows. Generate traffic on your own test network and click **Stop**.
3. Select a row in **Frame history** to view decoded fields and the original bytes. Use **Type**, **Protocol** and **Filter** to narrow the list.
4. Click **Export PCAP** to open the matching frames in Wireshark. The export includes the original FCS. Timestamps are approximate and the classic PCAP file omits channel metadata.

The sniffer listens on one channel, sends no acknowledgments and pauses between windows. A capture can miss frames. For authorized captures, **Local Zigbee decoding** can authenticate supported Zigbee frames with keys you supply. **Clear keys** removes those keys from the page. Pairing does not populate the sniffer's key fields. Keep credentials and private captures out of public issues.

![Radio154 Packet Sniffer showing Zigbee traffic and IEEE 802.15.4 acknowledgments on channel 11](https://github.com/user-attachments/assets/171ed7bb-af12-473b-b7c7-87ceb78457c4)

*This capture uses the optional 320 MHz receiver. The standard receiver is available at 160 MHz.*

### Inspect the radio

- **Radio bench → Survey channels** compares activity across channels 11–26. Wi-Fi and Bluetooth also contribute energy. Use **Request beacons** to identify Zigbee networks.
- **Capture → Fetch I/Q** retrieves a sample block for the waveform viewer. Use **Dump .txt** to save a recording and **Open dump** to inspect it offline.
- **Listen** and **Long RX** test reception. **Transmit**, **Ping** and **Reliable TX** generate test traffic. Use a compatible test peer on an isolated channel for these experiments.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| Arduino reports missing headers or assembly symbols | Extract the complete repository. Keep `ESP8266v1.ino` beside `src/`, including `Stream154.S` with an uppercase `.S`. |
| CPU or MMU build error | Use core 3.1.2, 160 MHz and the 48 KB IRAM option without a second heap. Keep the firmware's hardware checks enabled. |
| **Connect USB** fails | Close Serial Monitor, Serial Plotter and other browser tabs using the port. Check the USB cable and try the localhost method. |
| No networks appear | Confirm **Active · request beacons**. Try two or three passes on the known channel and move closer. A passive scan may hear nothing. |
| Only routers appear or the coordinator says **Not seen** | Choose **Coordinator 0x0000** and run **Check network**. Verify the channel and both PAN IDs. Only routers observed on this network are selectable. |
| **Closed** or **Full** | Recheck the permit timer for the selected parent and its end-device capacity. Another router may advertise a different state. |
| **Pair device** is unavailable | Wait for the current operation to finish. Check the selected network, saved association and `RADIO154_CLOCK_LAB` setting. If already authorized, resume polling. |
| An address appears but authorization times out | Match the EUI-64, confirm reception and check the coordinator's joining policy. A successful association can precede a failed Trust Center exchange. |
| Zigbee2MQTT shows an old model or an incomplete interview | Start polling and keep the console visible. Run a new interview on the existing device in Zigbee2MQTT. An attached device does not need joining reopened for this. |
| **Send report** is disabled or values stay unchanged | Confirm **Authorized** and **Saved on board → Yes**. Apply edits first, send the report and check **Exposes**. Polling alone does not publish measurements. |

## Scope and limitations

- **Radio** — 2.4 GHz IEEE 802.15.4, channels 11–26, 250 kbit/s, half-duplex. The ESP8266 uses its only radio for these operations. Concurrent Wi-Fi networking is unavailable.
- **Zigbee** — One experimental end device, one parent and a limited set of endpoint and commissioning functions. Coordinator mode, routing, binding, automatic parent switching, secure rejoin and key rotation are outside this version.
- **Storage** — The board keeps its credentials and counters in ordinary flash. Its 4 KiB journal has finite capacity. Protect the board and its flash contents.
- **Testing** — Both direct and router-assisted joins have been demonstrated. In a separate channel 25 bench test, an ESP32-C6 coordinator received all three reports in each of nine test sets. Those results describe the test setup. Range, loss rates and long-term stability depend on the hardware and radio environment.

## Credits and license

- **[kaboom748](https://github.com/kaboom748)** — ESP8266 radio implementation and Radio154 console. Related projects include [ESP8266-BluetoothLE](https://github.com/kaboom748/ESP8266-BluetoothLE) and [ESP-AnalogRadio](https://github.com/kaboom748/ESP-AnalogRadio).
- **Danilo Campos** — Parts of the Zigbee commissioning, packet layout and interview logic were adapted from [esp32s3-zigbee-sdr](https://github.com/daniloc/esp32s3-zigbee-sdr/tree/c87432a5798fa311e536ee1fff9355253b175e5c).
- **[Zigbee2MQTT](https://www.zigbee2mqtt.io/)** — The built-in WSDCGQ01LM converter interprets the virtual sensor reports.

Project source is licensed under [GPL-3.0-or-later](LICENSE). The original MIT notice for the adapted portions is reproduced below.

<details>
<summary>MIT license for the adapted esp32s3-zigbee-sdr code</summary>

```text
MIT License

Copyright (c) 2026 Danilo Campos

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

</details>
