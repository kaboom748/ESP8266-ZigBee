# Zigbee2MQTT on Windows with the ESP8266 Zigbee coordinator

Use this guide to connect the [ESP8266-ZigBee ZOH coordinator](https://github.com/kaboom748/ESP8266-ZigBee/tree/main/COORDINATOR_ZOH) to a standard installation of Zigbee2MQTT and open its web dashboard at **[http://127.0.0.1:8080/](http://127.0.0.1:8080/)**.

This setup uses Windows, two Wemos D1 mini boards, a local MQTT broker and the built-in Zigbee2MQTT web server. It requires no custom launcher, Docker or Home Assistant.

> [!IMPORTANT]
> **Already running Zigbee2MQTT?** Stop it before editing the configuration. Back up the entire `data` folder, including `zoh.save` and `zoh_config.json` if present. Skip the installation steps and follow the [existing installation instructions](#existing-installation). Keep your current network identity and keys.

## 1. Identify the coordinator port

First [flash and wire both boards](https://github.com/kaboom748/ESP8266-ZigBee/tree/main/COORDINATOR_ZOH/ESP8266-ZOHv1) using the matching firmware pair. Keep both boards powered.

| Board | Firmware | Windows port in this example |
|---|---|---|
| 1 · Coordinator and SPI master | `WEMO-ZOH-Z2M` | **COM28** — use this port in Zigbee2MQTT |
| 2 · Radio receiver and SPI slave | `WEMO-SPI-SLAVE` | COM37 — optional USB diagnostics |

Open **Device Manager → Ports (COM & LPT)** and find the port assigned to board 1. Replace `COM28` in this guide with that port. Board 2 sends received frames to board 1 over SPI.

Close the Arduino Serial Monitor and any other program using board 1. If you opened `Wemos-ZOH.html` for maintenance, click **Release port** before starting Zigbee2MQTT.

## 2. Install the Windows prerequisites

- [Node.js](https://nodejs.org/en/download) — choose the latest **24.x Windows x64 installer** and include npm.
- [Git for Windows](https://git-scm.com/download/win) — keep Git available from the command line.
- [Eclipse Mosquitto](https://mosquitto.org/download/) — install the Windows x64 version as a service. If you already have an MQTT broker, use it instead.

For a local Mosquitto installation, open **Services** from the Windows Start menu. Find **Mosquitto Broker** and start it if it is stopped. The example assumes the broker accepts local connections on port `1883`.

## 3. Install Zigbee2MQTT

Open a new **PowerShell** window. These commands install pnpm and download the official [Zigbee2MQTT 2.14.4 release](https://github.com/Koenkk/zigbee2mqtt/releases/tag/2.14.4) into your Windows user folder.

```powershell
npm.cmd install --global pnpm@11
Set-Location $HOME
git clone --depth 1 --branch 2.14.4 https://github.com/Koenkk/zigbee2mqtt.git
Set-Location .\zigbee2mqtt
pnpm.cmd install --frozen-lockfile
```

Wait for the installation to finish. Keep PowerShell open in the `zigbee2mqtt` folder.

## 4. Configure ZOH and the web server

### New network

Create the data folder and open the configuration file before starting Zigbee2MQTT for the first time.

```powershell
New-Item -ItemType Directory -Force .\data
notepad.exe .\data\configuration.yaml
```

If Notepad asks to create the file, select **Yes**. Paste the following YAML, change `COM28` to the port of board 1 and save the file as `configuration.yaml`. Make sure Windows has not added a `.txt` extension.

```yaml
version: 5

mqtt:
  base_topic: zigbee2mqtt
  server: mqtt://127.0.0.1:1883

serial:
  port: COM28
  adapter: zoh
  baudrate: 500000
  rtscts: false

advanced:
  adapter_concurrent: 1
  channel: 16
  network_key: GENERATE
  pan_id: GENERATE
  ext_pan_id: GENERATE

frontend:
  enabled: true
  host: 127.0.0.1
  port: 8080

homeassistant:
  enabled: false
```

If your broker requires authentication, add `user` and `password` under `mqtt`. Use the broker's actual address if it runs on another computer.

**Keep `adapter_concurrent: 1`.** The ESP8266 coordinator handles one outgoing transmission at a time. The `zoh` adapter runs the Zigbee network stack on the Windows PC. The boards handle the radio.

### Existing installation

With Zigbee2MQTT stopped, open its existing `data\configuration.yaml`. Merge these settings into the matching sections. Keep one copy of each YAML section.

```yaml
serial:
  port: COM28
  adapter: zoh
  baudrate: 500000
  rtscts: false

advanced:
  adapter_concurrent: 1

frontend:
  enabled: true
  host: 127.0.0.1
  port: 8080
```

Preserve your MQTT settings, channel, network key, PAN ID, extended PAN ID and saved ZOH state. **Use `GENERATE` only when creating a new network.** Switching from a different coordinator type may require a separate migration or re-pairing.

## 5. Start Zigbee2MQTT and open the dashboard

Run these commands in PowerShell.

```powershell
Set-Location "$HOME\zigbee2mqtt"
pnpm.cmd start
```

Keep the PowerShell window open. Once the log confirms that the serial port opened, MQTT connected and Zigbee2MQTT started, open **[http://127.0.0.1:8080/](http://127.0.0.1:8080/)** on the same PC.

The `frontend` section enables the HTTP server. The `127.0.0.1` address restricts the dashboard to this computer. The example has no web password. Keep it local.

| Interface | Purpose |
|---|---|
| `http://127.0.0.1:8080/` | Pair devices, view readings and manage the Zigbee network |
| `mqtt://127.0.0.1:1883` | Exchange MQTT messages with the broker |
| `Wemos-ZOH.html` | Inspect the ESP8266 hardware over USB. Use board 2 for live diagnostics while Zigbee2MQTT owns board 1. |

To add a device, select **Permit join (All)** in the dashboard, put the device into pairing mode and wait for the interview to finish. Disable joining when done.

## 6. Stop or restart

Press **Ctrl+C** in the PowerShell window and wait for Zigbee2MQTT to shut down. Closing the browser tab leaves the service running.

To start it again, including after a Windows restart, open PowerShell and run the same two commands.

```powershell
Set-Location "$HOME\zigbee2mqtt"
pnpm.cmd start
```

## Troubleshooting

| Symptom | What to check |
|---|---|
| `pnpm.cmd` is not recognized | Reopen PowerShell after installing pnpm. Confirm that Node.js and npm are on your Windows PATH. |
| Serial port busy or access denied | Confirm the COM number for board 1. Release the port in the USB console and close other serial monitors or Zigbee2MQTT instances. |
| Cannot connect to MQTT | Check that Mosquitto is running and that the broker address, port and credentials are correct. |
| Dashboard does not open | Check the startup log, the `frontend` indentation and port `8080`. Stop any conflicting web service or choose a different port and update the URL. |
| Dashboard opens but no devices respond | Check power to board 2, the common ground and all six SPI and control signals. Verify that both boards run the same firmware release. |

> [!NOTE]
> This guide uses stock Zigbee2MQTT. The ESP8266 coordinator is experimental. The project's original bench also used host-side changes for routing, joining and device recovery. Behavior with sleeping devices and multiple routers can differ on a stock installation.

## References

- [ESP8266-ZigBee coordinator hardware and wiring](https://github.com/kaboom748/ESP8266-ZigBee/tree/main/COORDINATOR_ZOH/ESP8266-ZOHv1)
- [Zigbee2MQTT installation on Windows](https://www.zigbee2mqtt.io/guide/installation/05_windows.html)
- [Zigbee2MQTT frontend settings](https://www.zigbee2mqtt.io/guide/configuration/frontend.html)
- [Zigbee2MQTT MQTT settings](https://www.zigbee2mqtt.io/guide/configuration/mqtt.html)
