# Zigbee coordinator for two Wemos D1 minis

**Connect Zigbee2MQTT to board 1, `WEMO-ZOH-Z2M`.** Board 2, `WEMO-SPI-SLAVE`, receives Zigbee frames. Keep it powered even when you do not use its USB diagnostics port.

[Build V1 step by step](ESP8266-ZOHv1/README.md) · [Wiring table](ESP8266-ZOHv1/README.md#3-wire-the-two-boards) · [Zigbee2MQTT setup](ESP8266-ZOHv1/README.md#5-configure-zigbee2mqtt) · [Live diagnostics](ESP8266-ZOHv1/README.md#7-watch-live-traffic)

> [!WARNING]
> The official Home Assistant Zigbee2MQTT add-on currently does not accept the `zoh` (Zigbee on Host) adapter in its configuration interface. We recommend using a standalone installation of Zigbee2MQTT. Alternatively, you can configure the adapter manually using the Home Assistant File Editor by editing `/homeassistant/zigbee2mqtt/configuration.yaml`. Make sure to clear the **Serial** field in the add-on configuration by setting it to `{}` to prevent Home Assistant from overriding your settings. Use the following serial configuration:
>
> ```yaml
> serial:
>   port: /dev/ttyUSB0
>   adapter: zoh
>   baudrate: 500000
>   rtscts: false
> advanced:
>   adapter_concurrent: 1
> ```
>
> Replace `/dev/ttyUSB0` with the actual serial port assigned to your **WEMO-ZOH-Z2M** coordinator.


> [!WARNING]
> This coordinator requires `adapter_concurrent: 1` in the `advanced` section of your Zigbee2MQTT configuration. The firmware currently supports only one outgoing transmission at a time. Concurrent requests and aggressive polling may cause transmission failures. Avoid polling devices too frequently and stagger requests whenever possible. This coordinator is still experimental and is currently intended for small Zigbee networks with light to moderate traffic.

> [!TIP]
> This project is ideal for testing Zigbee devices, experimenting with the Zigbee protocol, and hosting your own small Zigbee network when all you have on hand is a pair of Wemos D1 Mini ESP8266 boards. No dedicated Zigbee radio module is required!

## What the two boards do

ZOH stands for **Zigbee on Host**. The computer running Zigbee2MQTT manages the network, devices and keys. The two ESP8266 boards work together as one radio. Board 2 listens for frames and passes them to board 1 over SPI, the wired link between the boards. Board 1 handles transmissions and quick acknowledgments, then exchanges frames with the host over USB.

| Board | What to plug in | What opens the serial port |
| --- | --- | --- |
| **1 · [WEMO-ZOH-Z2M](ESP8266-ZOHv1/WEMO-ZOH-Z2M/)** | USB data cable to the Zigbee2MQTT computer | Zigbee2MQTT during normal use. The HTML page in **Maintenance** mode only after Zigbee2MQTT stops. |
| **2 · [WEMO-SPI-SLAVE](ESP8266-ZOHv1/WEMO-SPI-SLAVE/)** | USB power, or a USB data cable to a computer for live diagnostics | The HTML page in **Diagnostics** mode. Zigbee2MQTT never needs this port. |

The names above identify the firmware on each board. Windows and Linux may show identical USB adapter names. Label the boards and note which port appears when you plug in each one.

## Your first build

1. Get two **ESP8266** D1 minis with 4 MB flash, two USB data cables and seven short jumper wires. Use a computer with Zigbee2MQTT and access to an MQTT broker.
2. [Download the repository ZIP](https://github.com/kaboom748/ESP8266-ZigBee/archive/refs/heads/main.zip), extract it and open `COORDINATOR_ZOH/ESP8266-ZOHv1/`. [Flash each board](ESP8266-ZOHv1/README.md#2-flash-one-board-at-a-time) with its own sketch.
3. Unplug both boards. [Connect the seven wires](ESP8266-ZOHv1/README.md#3-wire-the-two-boards), then power both boards. Two connections cross pin numbers. Board 1 **D1** goes to board 2 **D8**, and board 1 **D0** goes to board 2 **D1**.
4. Open the downloaded [Wemos-ZOH.html](ESP8266-ZOHv1/Wemos-ZOH.html) in desktop Chrome or Edge. [Test the wiring](ESP8266-ZOHv1/README.md#4-test-the-wiring) on board 1, then click **Release port**.
5. [Configure Zigbee2MQTT](ESP8266-ZOHv1/README.md#5-configure-zigbee2mqtt) with board 1's port. Use `zoh` at `500000` baud, `rtscts: false` and `adapter_concurrent: 1` under `advanced`. Start Zigbee2MQTT and [pair one nearby device](ESP8266-ZOHv1/README.md#6-pair-your-first-device).
6. To watch traffic while Zigbee2MQTT runs, open **Diagnostics** on board 2. You can leave this page closed during normal operation.

## What to expect from V1

- **Start with a small test network.** Send one command at a time. Space out periodic reads and wait for an interview to finish before pairing another device. No maximum device count or range has been established.
- **Leave the host running.** It holds the network state. Keep its data directory, including `zoh.save`, private and backed up. The boards alone cannot restore a lost network.
- **Expect occasional missed frames.** The receiver briefly pauses between listening windows. Retries help, but an offline router or a sleeping sensor can delay recovery. Test the alert and the return to normal before relying on an automation.
- **Treat signal readings as relative.** V1 does not provide calibrated received power in dBm. [Read the counters](ESP8266-ZOHv1/README.md#7-watch-live-traffic) before drawing conclusions from a low or missing LQI.
- **Use this as an experimental coordinator.** It has no Zigbee certification. The firmware briefly runs the ESP8266 at 320 MHz during radio operations, beyond its rated clock. Keep independent protection for critical alarms and controls.

The screenshots below come from a test network that used additional host software for pairing, routing, retries and link quality. The public V1 folder contains the firmware for both boards and the browser console. See [host compatibility](ESP8266-ZOHv1/README.md#host-compatibility) for what to expect from a standard Zigbee2MQTT installation.

## Zigbee2MQTT on the test network

**Devices** shows the paired sensors and thermostats. A battery device may need to wake up before its first link quality reading appears.

<img width="1908" height="547" alt="Capture d’écran 2026-12-27 222918" src="https://github.com/user-attachments/assets/62657238-e7cd-4c90-85bb-0db4197af10e" />

**Network map** shows reported relationships between the coordinator, routers and their children. A sleeping device can remain on an old branch until the map updates.

<img width="1754" height="854" alt="Capture d’écran 2026-12-27 223223" src="https://github.com/user-attachments/assets/396f21df-c7e2-453f-b8ad-82ef1cf8841e" />

## Wemos USB console

**Diagnostics on board 2** shows live activity while board 1 stays connected to Zigbee2MQTT.

<img width="1038" height="946" alt="11111" src="https://github.com/user-attachments/assets/4fd9243c-c34f-49b4-8d86-b2622590d0f3" />

**Wiring on board 1** checks six signals and the SPI exchange. Always check the seventh wire, ground, by hand. 5V - 5V if daisy-chain with 1 usb....

<img width="1442" height="924" alt="222222222" src="https://github.com/user-attachments/assets/57d2f462-65f1-4d63-89ad-0b2e1badcf5c" />

**Survey on board 1** compares channel activity before you create a network. The scan leaves the selected channel unchanged.


<img width="1398" height="919" alt="33333" src="https://github.com/user-attachments/assets/6ffc9c33-6374-4f08-b6aa-19481652c2e0" />


> [!NOTE]
> **No separate coordinator backup is required with ZOH (Zigbee on Host).** The Zigbee network state, coordinator identity, security keys and device information are stored directly on the host computer rather than in the Wemos firmware. You can replace, reflash or upgrade either Wemos board without normally having to re-pair your Zigbee devices, provided the existing host data is preserved. Regular backups of the entire Zigbee2MQTT data directory, including `zoh.save`, `zoh_config.json`, `configuration.yaml` and `database.db`, are still strongly recommended to protect against data loss or host failure.
