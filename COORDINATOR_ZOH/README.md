


SOON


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

<img width="1908" height="547" alt="Capture d’écran 2026-12-27 222918" src="https://github.com/user-attachments/assets/62657238-e7cd-4c90-85bb-0db4197af10e" />

<img width="1754" height="854" alt="Capture d’écran 2026-12-27 223223" src="https://github.com/user-attachments/assets/396f21df-c7e2-453f-b8ad-82ef1cf8841e" />

<img width="1038" height="946" alt="11111" src="https://github.com/user-attachments/assets/4fd9243c-c34f-49b4-8d86-b2622590d0f3" />

<img width="1442" height="924" alt="222222222" src="https://github.com/user-attachments/assets/57d2f462-65f1-4d63-89ad-0b2e1badcf5c" />

<img width="1398" height="919" alt="33333" src="https://github.com/user-attachments/assets/6ffc9c33-6374-4f08-b6aa-19481652c2e0" />
