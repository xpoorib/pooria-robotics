# Roadmap

## Completed in v0.1.0
- Verified POORIA 0.1.0 runtime capabilities and limitations against source.
- Shipped full POORIA-first robotics SDK (`src/*.por`) running on stock `por`.
- Shipped dependency-free C11 host hardware bridge (`pooria-hw-bridge`) with
  POSIX `termios` UART/PTY, Linux GPIO v2 chardev, I2C, SPI, sysfs PWM, and
  raw-hex TCP relay.
- Shipped optional `por-robotics` patched runtime (`integration/`).
- Shipped Arduino Uno & ESP32 companion sketches (`firmware/`).
- Verified simulator, C bridge (GCC/Clang + ASan/UBSan), real PTY UART,
  watchdog auto-estop, and live loopback MQTT 3.1.1 broker in automated tests,
  including fragmented/coalesced packets and acknowledgement matching.

## Planned (v0.2.0) — Physical Hardware Validation
- Bench-verify Raspberry Pi 4/5 GPIO v2, I2C (MPU-6050, BMP280), SPI, and
  sysfs PWM; document measured latencies and wiring photos.
- Bench-verify Arduino Uno R3 and ESP32 DevKit v1 companion sketches with
  `arduino-cli` compilation in CI and real USB serial loopback tests.
- Add `nmcli` and BlueZ (`bluetoothctl`/DBus) argv-only Wi-Fi/BLE scan &
  connect implementations in `pooria-hw-bridge`.
- Add external ADC helpers (ADS1115 over I2C, MCP3008 over SPI) for
  Raspberry Pi analog sensors.

## Planned (v0.3.0) — Companion Firmware & Control Expansion
- Add Raspberry Pi Pico (RP2040) companion firmware (C SDK or MicroPython).
- Add physical quadrature encoder sampling/drivers, then connect measured
  wheel-angle deltas to the existing odometry API and sensor-fused EKF/Madgwick AHRS.
- Add optional TLS termination guidance / mutual-TLS proxy (`stunnel`) for
  remote MQTT brokers (never roll custom crypto).
- Add ESP32 Wi-Fi TCP listener mode with token auth and OTA rollback hooks.
- Implement a host serial sketch-to-RPC adapter with framing, response matching,
  buffering, timeouts, and capability negotiation.

## Long-Term (Dependent on Upstream `pooria-language`)
- Native async event loop when POORIA ships async I/O.
- Direct microcontroller compilation only if/when `pooria-language` gains a
  C/LLVM/bare-metal code generator and minimal no-GC or tiny-arena runtime.
