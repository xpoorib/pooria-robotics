# Compatibility Matrix

This document strictly distinguishes **verified in automated CI** from
**implemented but untested on physical hardware**, **planned**, and
**unsupported**.

## Execution & Board Support

| Platform / Board | Execution Model | Status | Notes |
|---|---|---|---|
| Host Simulation (`sim-generic`) | Stock `por` VM | **Tested in CI** | All 7 POORIA test suites + 5 sim examples pass |
| Linux Host Bridge (`pooria-hw-bridge`) | C11 daemon + stock `por` | **Tested in CI (loopback & real PTY)** | GCC, Clang, ASan/UBSan, PTY `termios`, watchdog, token auth, MQTT 3.1.1 relay |
| Optional `por-robotics` runtime | Patched `por` + `RoboticsNative` | **Build & PTY-tested locally / CI** | Does not modify upstream `pooria-language` |
| Raspberry Pi 4 / 5 (Linux) | Stock `por` + `pooria-hw-bridge` | **Implemented; untested on physical hardware** | Chardev GPIO v2, `i2c-dev`, `spidev`, sysfs PWM; needs external ADC (ADS1115/MCP3008) |
| Arduino Uno R3 (ATmega328P, 5V) | Companion C++ firmware (`firmware/arduino_uno_bridge/`) | **Implemented; untested on physical hardware** | Talks JSON-lines over USB serial 115200 8N1; POORIA does NOT run on AVR |
| ESP32 DevKit v1 (3.3V) | Companion C++ firmware (`firmware/esp32_bridge/`) | **Implemented; untested on physical hardware** | Talks JSON-lines over USB serial; POORIA does NOT run on Xtensa/RISC-V bare metal |
| Raspberry Pi Pico (RP2040) | Companion firmware | **Planned** | Not implemented yet |
| Direct POORIA execution on MCUs | Native MCU binary | **Unsupported** | Blocked by upstream `pooria-language` bytecode-only VM |

## Subsystem Verification Matrix

| Subsystem | Tested in CI | Real OS / Wire Path Implemented | Physical Hardware Needed |
|---|---|---|---|
| GPIO digital I/O & edge count | Sim + Bridge RPC | Linux `gpio.h` v2 chardev | Raspberry Pi / Linux SBC |
| Analog ADC / DAC | Sim + Bridge RPC | Companion MCU sketches | Arduino / ESP32 / ADS1115 |
| PWM duty & servo pulses | Sim + Bridge clamp | Linux sysfs PWM & MCU LEDC/Timer | Pi / Arduino / ESP32 |
| DC motor & Stepper | Sim + Safety hooks | H-bridge via GPIO/PWM; stepper MCU only | L298N/TB6612FNG/A4988 |
| Serial / UART | Sim + **Real POSIX PTY (`termios`)** | POSIX `termios` 300..921600 baud | USB-TTL / MCU |
| I2C & SPI | Sim + Bridge RPC | Linux `i2c-dev` & `spidev` ioctls | MPU-6050 / BMP280 / SPI slave |
| Temp / Distance / IMU / Motion | Sim + datasheet vectors | I2C MPU-6050 via bridge; HC-SR04 on MCU | Physical sensors |
| MQTT 3.1.1 | Sim + **Real loopback TCP broker** | Raw-hex TCP relay through bridge | Any MQTT 3.1.1 broker (e.g. Mosquitto) |
| Wi-Fi & Bluetooth/BLE | Sim + sysfs discovery | `/sys/class/net` & `/sys/class/bluetooth` | `nmcli`/BlueZ integration planned |
| IoT Registry / Shadow / OTA check | **Tested in CI** | Pure POORIA | N/A |
| PID, Filters, Kinematics, Motion, Sim | **Tested in CI** | Pure POORIA | N/A |
| Safety Limits, E-stop, Watchdog | **Tested in CI (POORIA + ASan/UBSan)** | SDK + Bridge + Firmware | Always add physical power-cut E-stop |
