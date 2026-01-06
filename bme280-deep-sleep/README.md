# BME280 Deep Sleep Telemetry (ESP32 + MQTT)

Firmware for ESP32 that reads a BME280 sensor over I2C and publishes telemetry to an MQTT broker. It is optimized for low power by using deep sleep between measurements, while still providing a short configuration window after a cold boot.

## Behavior

### Cold boot / reset (configuration window)
- Starts a UART console for **60 seconds**.
- During this window it also connects to Wi‑Fi, starts MQTT, and publishes telemetry periodically (`pub_ms`).
- After 60 seconds, it switches to deep sleep and continues in low-power loop mode.

You can extend the window by running: `console reset`.

### Timer wake (deep sleep cycle)
- Wakes up by timer.
- Connects to Wi‑Fi.
- Connects to MQTT.
- Reads BME280 once and publishes once.
- Immediately goes back to deep sleep for `pub_ms`.

## Telemetry

- MQTT topic: `mqtt_topic`
- Payload (JSON):
  ```json
  {"temperature":23.45,"humidity":56.78,"pressure":1013.25}
  ```

QoS is set to 1 in the current firmware.

## Configuration

Configuration is stored in NVS namespace `cfg` and can be managed through the UART console.

### Keys
- `wifi_ssid` (string)
- `wifi_pass` (string)
- `mqtt_uri` (string), e.g. `mqtt://192.168.1.10`
- `mqtt_topic` (string), e.g. `esp32/bme280`
- `device` (string) MQTT username
- `pub_ms` (int) publish interval during console window AND deep sleep interval afterwards
- `i2c_sda` (int) GPIO number
- `i2c_scl` (int) GPIO number
- `i2c_hz` (int) I2C frequency (Hz)
- `bme_addr` (int) BME280 I2C address (supports hex, e.g. `0x76`)

### Default values (if nothing is stored in NVS)
- `wifi_ssid`: `Katya`
- `wifi_pass`: `Katushka_200425`
- `mqtt_uri`: `mqtt://192.168.68.58`
- `mqtt_topic`: `esp32/bme280`
- `pub_ms`: `5000`
- `i2c_sda`: `21`
- `i2c_scl`: `22`
- `i2c_hz`: `100000`
- `bme_addr`: `0x76`
- `device`: `device123`

## UART Console

- UART0, 115200 baud, 8N1.

### Commands
- `list`
- `get <key>`
- `set <key> <value>`
- `console reset` (extends config window by +60s)
- `log on|off`
- `log level none|error|warn|info|debug|verbose`
- `reboot`
- `factory_reset` (clears NVS `cfg` namespace)

Notes:
- Some changes require reboot (Wi‑Fi/MQTT identity/I2C pins/address).
- `pub_ms` is applied live for delays, but also affects the next deep sleep interval.

## Build / Flash (ESP-IDF)

From the project root:
```sh
idf.py set-target esp32
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

## Hardware

- ESP32
- BME280 on I2C:
  - SDA: `i2c_sda`
  - SCL: `i2c_scl`
  - Address: `bme_addr` (commonly `0x76` or `0x77`)

Power: for deep sleep testing, ensure the board/sensor wiring supports low-power operation.
