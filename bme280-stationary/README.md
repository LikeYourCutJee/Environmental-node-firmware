# bme280-stationary

Firmware project for reading environmental data from a Bosch **BME280** sensor (temperature, humidity, pressure) in a stationary setup and publishing/printing the measurements.

## Features

- Reads **temperature**, **humidity**, and **pressure** from BME280
- Supports **I²C** wiring (typical for BME280 breakouts)
- Designed for continuous/periodic sampling
- Outputs measurements (e.g., serial log / network publish — depending on your firmware configuration)

## Hardware

- Microcontroller board (any board supported by this firmware project)
- **BME280** sensor module
- Jumper wires
- Optional: USB cable for power/flash/serial

## Wiring (I²C)

Typical connections (verify your board pinout):

| BME280 | MCU |
|-------|-----|
| VCC   | 3.3V (preferred) |
| GND   | GND |
| SDA   | I²C SDA |
| SCL   | I²C SCL |

Notes:
- Many BME280 modules tolerate 5V, but **3.3V** is safest.
- Some boards require pull-ups on SDA/SCL; many breakout boards already include them.
- Common I²C addresses: `0x76` or `0x77` (depends on the SDO pin / module default).

## Software prerequisites

- Toolchain/IDE used by this repository (e.g., PlatformIO, Arduino IDE, ESP-IDF, etc.)
- USB drivers for your board (if needed)

## Build & Flash

Because this repository can be used with different toolchains, use the workflow you already have configured in the project:

1. Connect the board over USB.
2. Build the firmware.
3. Flash/upload to the board.
4. Open a serial monitor/log viewer to confirm sensor readings.

If you want the README to include exact commands, add the toolchain used here (PlatformIO/Arduino/ESP-IDF) and the target board model.

## Configuration

Common parameters you may need to set in the firmware (names depend on implementation):

- I²C pins (SDA/SCL) if not default
- I²C address (`0x76` / `0x77`)
- Sampling interval (e.g., every N seconds)
- Output method (serial/network) and related settings

## Expected output

Typical output contains:

- Temperature (°C)
- Humidity (%RH)
- Pressure (hPa)

Example (format may differ):
- `T=24.6C H=41.2% P=1008.3hPa`

## Troubleshooting

- **No sensor detected**:
  - Confirm wiring and power (3.3V/GND).
  - Scan I²C bus to confirm address (`0x76` vs `0x77`).
  - Ensure SDA/SCL pins match your board.
- **Unstable readings**:
  - Check power quality and cable length.
  - Avoid placing the sensor near heat sources (regulators, MCU, USB connector).
- **Compile/upload errors**:
  - Confirm the correct board/port is selected in your toolchain.

## License

Add license information here if this project is intended to be redistributed.
