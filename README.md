# POORIA Robotics

Official robotics, embedded systems, and IoT development framework for the
[POORIA](https://github.com/xpoorib/pooria-language) programming language.

Pre-1.0 (`0.1.0`) — open-source (MIT), zero paid infrastructure, zero external
dependencies beyond a C11 compiler, libc/POSIX headers, and Python 3 for
end-to-end integration tests.

## What POORIA 0.1.0 Can Actually Do (Verified from Runtime Source)

We inspected `xpoorib/pooria-language` (`b52ee819d0db11346a1edef8ec707cb721896152`,
`pooria 0.1.0`) before writing a line of code:

- POORIA compiles to **custom bytecode (`.pbc`)** executed by a C11 stack VM
  with a mark-sweep GC.
- Stock `por` includes `Math`, `Strings`, `Collections`, `Files`, `Time`,
  `JSON`, `Binary` (fixed-width ints/floats, CRC-32, hex, base64), `Net`
  (blocking TCP sockets), and `HTTP`/`Web`/`API`/`DB`.
- Stock `por` does **not** include native `termios` serial, `/dev/gpiochip*`,
  `/dev/i2c-*`, `/dev/spidev*`, sysfs PWM, Bluetooth/BLE, Wi-Fi, raw binary
  non-UTF-8 TCP buffers (`bin_bytes_str` enforces strict UTF-8), C FFI
  (`dlopen`), or a microcontroller compiler backend (no AVR, Xtensa, RISC-V
  bare-metal, or Cortex-M target).

### Architecture

To keep the SDK **honest, immediately usable on stock `por`, and capable of
real host hardware I/O**, POORIA Robotics has three cleanly separated layers:

1. **POORIA Robotics SDK (`src/*.por`)** — runs on **stock `por` 0.1.0**:
   HAL (`sim` and `bridge` backends), GPIO, digital/analog I/O, PWM, Servo/DC
   motor/Stepper, Serial/UART framing (CRC-32), I2C, SPI, Temperature/Distance/
   IMU/Motion sensors, Wi-Fi/BLE abstractions, MQTT 3.1.1 wire codec & client,
   IoT device registry/shadow, PID & filters, diff-drive & 2-DOF/3-DOF arm
   kinematics, movement abstractions, world simulator, safety guard & E-stop,
   device discovery, and diagnostics.
2. **Host Hardware Bridge (`native/pooria_hw_bridge.c`)** — dependency-free
   C11 daemon speaking **JSON-lines RPC v1** over localhost TCP (`127.0.0.1`
   default) with token auth, watchdog auto E-stop, hard PWM duty clamp, real
   POSIX `termios` UART/PTY, Linux `gpio.h` v2 chardev, `i2c-dev`, `spidev`,
   sysfs PWM, raw-hex TCP relay (enabling real binary MQTT 3.1.1 from stock
   `por`), and `/dev/*` + `/sys/class/*` device discovery.
3. **Optional Extensions**:
   - `integration/` — optional patched `por-robotics` binary (same pattern as
     `xpoorib/pooria-db`) adding in-process `RoboticsNative` serial/hex-TCP
     natives.
   - `firmware/` — open-source **C++/Arduino companion firmware** for Arduino
     Uno R3 and ESP32 DevKit v1 (NOT native POORIA execution on MCUs).

The companion sketches use JSON-lines over USB serial, but **no host
sketch-to-RPC adapter is implemented**. `Bus.uart_*` provides raw serial I/O,
while `Hal.connect_bridge` connects only to the host TCP bridge. A future
adapter must implement serial framing, request/response matching, buffering,
and capability negotiation before the sketches can be used as a HAL backend.

## Feature Status: Tested vs Untested vs Planned

| Capability | Status | Details |
|---|---|---|
| GPIO digital I/O, PWM, debounce, LED/Button | **Tested (sim + bridge RPC/PTY)** | Physical `/dev/gpiochip*` & sysfs PWM implemented, untested on hardware in CI |
| Analog ADC/DAC | **Simulated; companion handlers only** | Real host ADC/DAC is unsupported; companion sketches have no host serial RPC adapter |
| Servo, DC motor (H-bridge), Stepper control | **Tested (sim + safety)** | Clamping, deadband, slew limiting, E-stop hooks; real stepper pulse trains are not implemented |
| Serial / UART (`termios`) + CRC-32 framed packets | **Tested (sim + real POSIX PTY)** | Verified byte-exact over real PTY via both bridge & optional `por-robotics` |
| I2C & SPI bus APIs | **Tested (sim + bridge RPC)** | Real Linux `i2c-dev` & `spidev` ioctls implemented, untested on hardware in CI |
| Temp (TMP36/LM35/DHT22/BMP280), Distance (HC-SR04/Sharp IR/VL53L0X), IMU (MPU-6050) & motion | **Tested (sim & datasheet vectors)** | Real HC-SR04 timing is unsupported by the current host bridge; companion sketches do not implement it |
| MQTT 3.1.1 codec & client | **Tested (sim + real TCP loopback broker)** | Text and binary payloads, fragmented/coalesced packets, and matched PUBACK/SUBACK IDs; `+`/`#` wildcards |
| Wi-Fi & Bluetooth/BLE | **Tested (sim); real operations unsupported** | Host bridge discovers interfaces only; real scan/connect/GATT operations require future adapters |
| IoT device registry, shadow, command gating, OTA manifest structure | **Tested** | Structural checks only; no cryptographic signature verification or OTA flashing |
| PID, LPF, complementary filter, diff-drive & 2-DOF/3-DOF arm FK/IK | **Tested** | Analytical IK via `atan2`, reachability & joint-limit guards, anti-windup |
| World simulator, obstacle raycast, collision E-stop | **Tested** | Deterministic, hardware-independent |
| Safety limits, latched E-stop, watchdog, fault log | **Tested (POORIA + C ASan/UBSan)** | Enforced in both SDK and C bridge / companion firmware |
| Arduino Uno R3 / ESP32 DevKit v1 | **Companion firmware; untested on physical boards** | Serial JSON-lines subset only; no host sketch-to-RPC adapter and not native POORIA execution on MCUs |
| Raspberry Pi 4 / 5 | **Host bridge; untested on physical board** | Linux chardev/i2c-dev/spidev/sysfs PWM |
| Raspberry Pi Pico (RP2040) | **Planned** | No companion firmware yet |
| Direct POORIA execution on microcontrollers | **Not supported** | Requires a future native/C/bare-metal POORIA backend |

See **[docs/COMPATIBILITY.md](docs/COMPATIBILITY.md)** for the full matrix.

## Quick Start

```sh
# 1. Build upstream POORIA compiler (pinned commit b52ee819)
git clone https://github.com/xpoorib/pooria-language.git ../pooria-language
make -C ../pooria-language por

# 2. Build bridge, run all unit tests, examples, PTY UART, MQTT loopback, ASan/UBSan
make POR=../pooria-language/por test test-c-asan

# 3. Check formatting and lint hygiene
../pooria-language/por lint src examples tests integration/lib
```

### Run individual examples

```sh
POR=../pooria-language/por
$POR run examples/01_led_control.por
$POR run examples/02_sensor_reading.por
$POR run examples/03_educational_robot.por
$POR run examples/04_robotic_arm_sim.por
$POR run examples/06_iot_mqtt_telemetry.por

# Live host hardware bridge demo (in two terminals):
./pooria-hw-bridge --sim --port 8765
BRIDGE_PORT=8765 $POR run examples/05_host_bridge_demo.por
```

## Documentation

- **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)** — runtime findings & SDK layers
- **[docs/COMPATIBILITY.md](docs/COMPATIBILITY.md)** — tested vs untested vs planned board matrix
- **[docs/HARDWARE_AND_WIRING.md](docs/HARDWARE_AND_WIRING.md)** — BOM, pinouts, ASCII wiring diagrams, electrical safety
- **[docs/HARDWARE_INTEGRATION.md](docs/HARDWARE_INTEGRATION.md)** — Raspberry Pi, Arduino, ESP32 setup & `por-robotics` build
- **[docs/PROTOCOL.md](docs/PROTOCOL.md)** — JSON-lines RPC v1 & CRC-32 serial framing spec
- **[docs/API.md](docs/API.md)** — module-by-module API reference
- **[docs/SAFETY.md](docs/SAFETY.md)** — limits, E-stop, watchdog & bench checklist
- **[SECURITY.md](SECURITY.md)** — threat model & security guarantees
- **[ROADMAP.md](ROADMAP.md)** — staged plan for hardware validation and future targets
- **[CHANGELOG.md](CHANGELOG.md)** — release notes & verification evidence

## Project Layout

```
src/            17 POORIA SDK modules (Core, Safety, Hal, Gpio, Pwm, Actuators,
                Bus, Sensors, Comms, Mqtt, Iot, Control, Kinematics, Motion,
                Sim, Diagnostics, Robotics)
native/         Dependency-free C11 host hardware bridge (pooria_hw_bridge.c)
integration/    Optional patched por-robotics native runtime builder & module
firmware/       Arduino Uno & ESP32 C++ companion sketches (not native POORIA)
examples/       6 runnable examples (LED, sensors, edu robot, arm, bridge, IoT/MQTT)
tests/          7 POORIA test suites + C ASan/UBSan unit tests + PTY/MQTT E2E tests
docs/           Architecture, compatibility, wiring, protocol, API, safety guides
.github/        CI (GCC, Clang, ASan/UBSan, por-robotics build) & Release workflows
```

## License

MIT License — see [LICENSE](LICENSE).
