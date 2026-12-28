# Zigbee2MQTT on Windows with the ESP8266 Zigbee coordinator

This guide takes you from a clean Windows 10 or 11 x64 installation to controlling a Zigbee device from **[http://127.0.0.1:8080/](http://127.0.0.1:8080/)**. You need two Wemos D1 mini boards running the [ESP8266-ZigBee ZOH firmware](https://github.com/kaboom748/ESP8266-ZigBee/tree/main/COORDINATOR_ZOH), a USB data cable, power for both boards and a Zigbee device to try.

**Zigbee2MQTT needs a running MQTT broker even if you only use its web dashboard.** This guide installs Eclipse Mosquitto on the same PC. Zigbee2MQTT provides its own web server. You can use this setup without Home Assistant, Docker or a custom startup script.

| Component | Where it runs | What it does |
|---|---|---|
| Eclipse Mosquitto | `mqtt://127.0.0.1:1883` | Handles MQTT messages for Zigbee2MQTT |
| Zigbee2MQTT | `http://127.0.0.1:8080/` | Hosts the dashboard and runs the ZOH Zigbee stack on Windows |
| Wemos pair | USB to board 1, SPI between boards | Acts as one Zigbee coordinator |

> [!IMPORTANT]
> **Already running Zigbee2MQTT?** Stop it and back up the entire `data` folder, including `configuration.yaml`, `database.db`, `zoh.save` and `zoh_config.json` if present. Keep your current network identity and keys. Identify the coordinator port below, then follow the [existing installation instructions](#existing-installation).

## 1. Connect the Wemos boards

[Flash and wire both boards using the project's hardware guide](https://github.com/kaboom748/ESP8266-ZigBee/tree/main/COORDINATOR_ZOH/ESP8266-ZOHv1). Use the matching firmware pair from the same release. Connect the SPI and control lines and a common ground before powering the boards.

| Board | Firmware | Example Windows port |
|---|---|---|
| 1. Coordinator and SPI master | `WEMO-ZOH-Z2M` | **COM28** for Zigbee2MQTT |
| 2. Radio receiver and SPI slave | `WEMO-SPI-SLAVE` | COM37 for optional USB diagnostics |

1. Press **Win+X**, choose **Device Manager** and expand **Ports (COM & LPT)**.
2. Plug board 1 into the PC with a USB data cable. Note the COM number that appears. Replace `COM28` throughout this guide with that number. If no port appears, try another data cable and install the USB serial driver for your board, such as the [CH340 driver from WCH](https://www.wch-ic.com/downloads/CH341SER_EXE.html) for a CH340-based D1 mini.
3. Make sure board 2 is powered as well. It passes received frames to board 1 over SPI. **Only board 1 goes in the Zigbee2MQTT configuration.**
4. Close Arduino Serial Monitor and any other program using board 1. If you opened `Wemos-ZOH.html` for maintenance, click **Release port** before starting Zigbee2MQTT.

## 2. Install and start the MQTT broker

If you already have a working MQTT broker, skip this step and use its address and credentials in step 5. Otherwise, install Mosquitto locally.

1. Open the [Eclipse Mosquitto download page](https://mosquitto.org/download/). Under **Windows**, download the **x64 installer**.
2. Run the installer, approve the Windows prompt and keep the default folder `C:\Program Files\mosquitto`. Select the Windows service option if offered. Finish the installation.
3. Press **Win+R**, type `services.msc` and press **Enter**.
4. Find **Mosquitto Broker** (service name `mosquitto`). Double-click it, set **Startup type** to **Automatic** and click **Apply**.
5. If the service is stopped, click **Start**. Confirm that **Service status** reads **Running**, then click **OK**.

With the default local-only configuration, Mosquitto accepts connections from this PC on port `1883` without a username or password. Leave the broker local. This setup needs no inbound firewall rule or router port forwarding.

### If the installer did not create a service

Only use this option when no broker is already running. Open **PowerShell** and run Mosquitto directly.

```powershell
& "$env:ProgramFiles\mosquitto\mosquitto.exe" -v
```

Look for a message about listening on port `1883`. **Leave this window open** and use a second PowerShell window for the rest of the guide. Running the service and this command at the same time can cause a port conflict.

## 3. Install Node.js and Git

1. Download the **Node.js 24.x Windows x64 installer** from [Node.js](https://nodejs.org/en/download). Run it with npm and the PATH option enabled.
2. Install [Git for Windows](https://git-scm.com/download/win). Keep the option that makes Git available from the command line.
3. Open a **new** Windows PowerShell window so it picks up the updated PATH. Use your normal Windows account.

## 4. Install Zigbee2MQTT

Run these commands in order, waiting for each one to finish. They install pnpm and download the official [Zigbee2MQTT 2.14.4 release](https://github.com/Koenkk/zigbee2mqtt/releases/tag/2.14.4) into your Windows user folder.

```powershell
npm.cmd install --global pnpm@11
Set-Location $HOME
git clone --depth 1 --branch 2.14.4 https://github.com/Koenkk/zigbee2mqtt.git
Set-Location .\zigbee2mqtt
pnpm.cmd install --frozen-lockfile
```

Wait for the installation to finish. Keep PowerShell open in the `zigbee2mqtt` folder.

## 5. Configure MQTT, ZOH and the web server

### New network

Create the configuration file **before the first start**. From the `zigbee2mqtt` folder, run the following commands.

```powershell
New-Item -ItemType Directory -Force .\data
notepad.exe .\data\configuration.yaml
```

If Notepad asks to create the file, select **Yes**. Paste the YAML below and replace `COM28` with the port of board 1. Keep the indentation as shown, using spaces. Save as `configuration.yaml` in the `data` folder. If you see a **Save As** dialog, select **All files** to prevent Notepad from adding `.txt`.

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

For a new installation, save the file and [continue to step 6](#6-open-the-web-dashboard). Do not paste the second example into the file.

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

## 6. Open the web dashboard

Make sure Mosquitto is still running. With both boards powered and the coordinator port free, run these commands in PowerShell. If you already had Zigbee2MQTT installed elsewhere, use its folder instead.

```powershell
Set-Location "$HOME\zigbee2mqtt"
pnpm.cmd start
```

The first startup can take a few minutes. Leave PowerShell open. Check the log for all three milestones. Exact wording may vary.

1. The coordinator serial port opens and Zigbee starts.
2. Zigbee2MQTT connects to the MQTT broker at `mqtt://127.0.0.1:1883`.
3. The frontend starts on port `8080` and the log reports that Zigbee2MQTT has started.

Open **[http://127.0.0.1:8080/](http://127.0.0.1:8080/)** in a browser on the same PC. The dashboard is restricted to this computer and has no web password in this example.

> [!TIP]
> A first-run setup form can appear on port `8080` before Zigbee2MQTT has connected to the coordinator and broker. If you see that form, check the configuration file in step 5. A successful serial connection alone is also insufficient. Zigbee2MQTT can shut down if the MQTT connection fails.

## 7. Confirm that commands and reports reach the Wemos pair

The two boards work together as **one coordinator**. You will see the Zigbee devices that join the network in **Devices**. The two Wemos boards do not appear as separate sensors.

1. Place a test Zigbee bulb or a Zigbee smart plug with a physical button near the coordinator. Use a device that is ready to join a new network.
2. In the dashboard, click **Permit join (All)**. Put the device in pairing mode according to its manual.
3. Wait for the device interview to complete successfully. Disable joining and open the device under **Devices**.
4. Under **Exposes**, switch the device on and off. Confirm that the bulb or plug physically changes state. This checks the outgoing command.
5. For a plug that reports its state, press its physical button and watch the state change in the dashboard. This checks the return path through the receiver board. With a contact sensor, open and close the contact and watch its reading update.

For optional live radio diagnostics, open the project's `Wemos-ZOH.html` in Chrome or Edge and connect it to **board 2** (COM37 in this example). Leave board 1 under Zigbee2MQTT's control.

## 8. Stop and restart

Press **Ctrl+C** in the Zigbee2MQTT window and wait for shutdown. Closing the browser tab leaves Zigbee2MQTT running. If you started Mosquitto in its own window, stop it last with **Ctrl+C**.

After a Windows restart, an automatic Mosquitto service starts on its own. If you used the [manual option](#if-the-installer-did-not-create-a-service), start Mosquitto again first. This guide starts Zigbee2MQTT manually. Open PowerShell, run these two commands and reopen the [dashboard](http://127.0.0.1:8080/).

```powershell
Set-Location "$HOME\zigbee2mqtt"
pnpm.cmd start
```

## Troubleshooting

| Symptom | What to check |
|---|---|
| `npm.cmd`, `pnpm.cmd` or `git` is not recognized | Reopen PowerShell after installation. Check that Node.js, npm and Git are on PATH. If only pnpm is missing, repeat the npm command in step 4. |
| `ECONNREFUSED 127.0.0.1:1883` | Start Mosquitto as described in step 2. Confirm the MQTT address in the YAML, then restart Zigbee2MQTT. |
| MQTT reports `Not authorized` | Check the broker's authentication settings. Supply the required `user` and `password` under `mqtt`. |
| Mosquitto reports that port `1883` is already in use | Check Services for a running broker. Use a single broker instance. |
| Serial port busy or access denied | Check the port for board 1. Release it in the USB console and close other serial monitors or Zigbee2MQTT instances. |
| Only the first-run form appears | Check that the file is `%USERPROFILE%\zigbee2mqtt\data\configuration.yaml` with no hidden `.txt` extension. Check YAML indentation and restart. |
| Dashboard unavailable or port `8080` is in use | Read the first error in PowerShell. Confirm that Zigbee2MQTT stayed running and `frontend.enabled` is true. Check for another application on port `8080`. |
| The dashboard opens but devices fail to join or respond | Check power on board 2, the common ground and all six SPI and control signals. Confirm matching firmware and enable joining during pairing. |

> [!NOTE]
> This guide uses stock Zigbee2MQTT. The ESP8266 coordinator is experimental. The project's original bench also used host-side changes for routing, joining and device recovery. Behavior with sleeping devices and multiple routers can differ on a stock installation.

## References

- [ESP8266-ZigBee coordinator hardware and wiring](https://github.com/kaboom748/ESP8266-ZigBee/tree/main/COORDINATOR_ZOH/ESP8266-ZOHv1)
- [Zigbee2MQTT installation on Windows](https://www.zigbee2mqtt.io/guide/installation/05_windows.html)
- [Zigbee2MQTT frontend settings](https://www.zigbee2mqtt.io/guide/configuration/frontend.html)
- [Zigbee2MQTT MQTT settings](https://www.zigbee2mqtt.io/guide/configuration/mqtt.html)
- [Mosquitto local-only mode and authentication](https://mosquitto.org/documentation/authentication-methods/)
- [Mosquitto command-line options](https://mosquitto.org/man/mosquitto-8.html)
