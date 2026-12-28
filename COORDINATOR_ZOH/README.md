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
