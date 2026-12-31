# Changelog

## 0.1.0 — 2026-12-23 (Initial Pre-1.0 Release)

### Added
- **Core POORIA Robotics SDK (`src/*.por`, 17 modules)** verified on stock
  `pooria 0.1.0` (`b52ee819d0db11346a1edef8ec707cb721896152`):
  - `Core`: error taxonomy, `ok_result`/`err_result`, finite/pin/I2C/byte
    validation, clamping, `acos`/`asin` via `atan2`, bitwise & endian decoders,
    safe device path checks.
  - `Safety`: motor speed/accel/current/servo/twist limits, slew limiting,
    watchdog checking, fault log ring buffer, latched E-stop with hooks and
    explicit operator reset confirmation.
  - `Hal`: deterministic `"sim"` backend with fault injection + `"bridge"`
    TCP JSON-lines RPC client.
  - `Gpio` & `Pwm`: digital read/write, edge counting, active-low LED,
    software-debounced button, normalized/voltage/raw ADC & DAC, PWM duty &
    pulse width with hardware/bridge-returned duty clamping.
  - `Actuators`: Servo (angle bounds & slew), H-bridge DC motor (direction,
    deadband, brake/coast, inversion, E-stop), Stepper (microstepping, max
    speed, E-stop disable).
  - `Bus`: UART/Serial with baud validation + CRC-32 framed packets, I2C scan/
    reg/block read/write with NACK errors, SPI full-duplex transfer.
  - `Sensors`: TMP36, LM35, DHT22 checksum-verified parser, BMP280 compensation,
    HC-SR04 temperature-compensated ultrasonic, Sharp GP2Y0A21 IR, I2C mm
    distance helper, MPU-6050 14-byte burst parser, gyro bias calibration,
    complementary orientation filter, PIR motion sensor.
  - `Comms`: Wi-Fi and Bluetooth/BLE abstractions with explicit simulation
    support; real scan/connect/GATT operations remain unsupported until adapters exist.
  - `Mqtt`: MQTT 3.1.1 wire codec (`CONNECT`, `CONNACK`, `PUBLISH` QoS 0/1,
    `PUBACK`, `SUBSCRIBE`, `SUBACK`, `PINGREQ`, `PINGRESP`, `DISCONNECT`),
    remaining-length varint, `+`/`#` wildcard matching, text and binary payload
    fields, `publish_bytes` client API, fragmented/coalesced stream decoding,
    acknowledgement ID checks,
    sim broker, and real TCP broker transport via `pooria-hw-bridge` raw-hex relay.
  - `Iot`: device registry, online/stale detection, desired/reported shadow
    delta, telemetry ring buffer, E-stop/capability command gating, and OTA
    manifest structural checks (not cryptographic signature verification).
  - `Control`: PID with anti-windup conditional integration, derivative on
    measurement, D-term low-pass filter, deadband, LPF, complementary filter,
    velocity ramping.
  - `Kinematics` & `Motion`: differential-drive FK/IK, explicit rad/s units,
    wheel-delta odometry, an explicitly simulated pose model, 2-DOF & 3-DOF
    arm analytical FK/IK, and waypoint navigation controller.
  - `Sim`: 2D box-obstacle world, rangefinder raycast, collision E-stop,
    2-DOF PID-tracked simulated arm.
  - `Diagnostics` & `Robotics`: board matrix, discovery, self-test JSON export.
- **Host Hardware Bridge (`native/pooria_hw_bridge.c`)**: dependency-free C11
  TCP JSON-lines RPC v1 daemon with localhost default bind, constant-time
  bearer token auth, watchdog auto E-stop, hard PWM duty clamp, real POSIX
  `termios` UART/PTY, Linux `gpio.h` v2 chardev, `i2c-dev`, `spidev`, sysfs
  PWM, raw-hex TCP relay, and `/dev/*` + `/sys/class/*` discovery.
- **Optional In-Process Runtime (`integration/`)**: `build.sh` +
  `natives_robotics.c` + `RoboticsNative.por` (following `pooria-db` pattern).
- **Companion Firmware (`firmware/`)**: Arduino Uno R3 and ESP32 DevKit v1
  C++ sketches (explicitly not native POORIA MCU execution).
- **Examples (6)**, **tests** (7 POORIA unit suites, C ASan/UBSan unit tests,
  Python E2E bridge/PTY/watchdog/MQTT-loopback suite), **docs**, and **GitHub
  Actions** CI & Release workflows.

### Known Honest Limitations
- No direct POORIA execution on microcontrollers.
- Physical Raspberry Pi, Arduino Uno, and ESP32 boards are not connected to CI
  and remain untested on physical hardware until bench validation.
- RP2040 companion firmware and full `nmcli`/BlueZ Wi-Fi/BLE connect commands
  are planned.
- The companion sketches have no host serial RPC adapter and implement only a
  subset of the host protocol; real Wi-Fi/BLE operations and physical encoder
  sampling remain unimplemented.
