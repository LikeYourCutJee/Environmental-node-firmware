# ENS160 + AHT21 MQTT Telemetry (ESP32, Deep Sleep, PPPoS Modem)

This project reads:
- **AHT21**: temperature, humidity
- **ENS160**: AQI, TVOC (ppb), eCO2 (ppm)

It publishes JSON telemetry to an MQTT broker and supports a console window on cold boot, then deep-sleep cycling.

## Network
The device goes online using a **cellular modem via AT commands (PPPoS)** over UART:
- **UART1 TX = GPIO17**
- **UART1 RX = GPIO16**
- Baud: `115200` (default)

APN is configured via NVS/console key `apn`/`modem_apn` (see below).

## MQTT
Defaults:
- Broker: `mqtt://192.168.68.58`
- Topic: `esp32/bme280` (name kept for compatibility)
- QoS: 1

Payload format:
```json
{
  "temperature": 23.45,
  "humidity": 45.67,
  "pressure": null,
  "aqi": 2,
  "tvoc_ppb": 123,
  "eco2_ppm": 650
}
```

### ENS160 warmup behavior
ENS160 needs time after init before its algorithm returns meaningful values.
Until the warmup window expires, gas fields are sent as `null` (not `0`) to avoid polluting server data.

## Boot / Deep Sleep behavior
- **Cold boot/reset**: console is available for ~60 seconds; telemetry is published periodically during this window.
- After the console window expires: device enters **deep sleep**.
- **Timer wakeup**: publish once (best-effort), then sleep again.

Deep sleep interval is the same as `pub_ms`.

## UART Console
Console is on **UART0 @ 115200**.

Commands:
- `list`
- `get <key>`
- `set <key> <value>`
- `console reset`
- `log on|off`
- `log level none|error|warn|info|debug|verbose`
- `telemetry log on|off`
- `reboot`
- `factory_reset`

## Configuration keys (NVS namespace: `cfg`)
- `mqtt_uri` (string)
- `mqtt_topic` (string)
- `device` (string) MQTT username
- `pub_ms` (int) publish period and deep-sleep interval
- `i2c_sda` (int)
- `i2c_scl` (int)
- `i2c_hz` (int)
- `apn` or `modem_apn` (string) modem APN (depends on file/firmware version)

## Hardware notes
- I2C defaults: SDA=GPIO21, SCL=GPIO22, 100kHz
- ENS160 address autodetect: `0x52` / `0x53`
- AHT21 address: `0x38`

## Build/Flash
Standard ESP-IDF flow:
- `idf.py set-target esp32`
- `idf.py menuconfig`
- `idf.py build flash monitor`

Make sure your ESP-IDF setup includes PPP/esp-modem support for PPPoS.
