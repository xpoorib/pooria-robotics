# Companion Microcontroller Firmware

**Important honesty note:** POORIA 0.1.0 (`xpoorib/pooria-language`) compiles to
custom bytecode (`.pbc`) executed by a C11 desktop/POSIX virtual machine. It
does **not** compile to AVR, Xtensa, RISC-V bare metal, or Cortex-M binaries.

Therefore, microcontrollers run lightweight, open-source **C++/Arduino companion
firmware** that implements the POORIA Robotics JSON-lines RPC protocol v1 over
USB Serial (or Wi-Fi TCP on ESP32).

| Sketch | Target Board | Transport | Status |
|---|---|---|---|
| `arduino_uno_bridge/arduino_uno_bridge.ino` | Arduino Uno R3 (ATmega328P, 5V) | USB Serial 115200 8N1 | Written; **untested on physical hardware in CI** |
| `esp32_bridge/esp32_bridge.ino` | ESP32 DevKit v1 (3.3V) | USB Serial 115200 or Wi-Fi TCP :8765 | Written; **untested on physical hardware in CI** |

## Built-in Safety Features in Companion Firmware

- **Hardware watchdog**: zeroes all PWM/motor outputs if no valid command arrives within `WATCHDOG_MS` (default `500 ms` on Uno, `1000 ms` on ESP32).
- **Latched E-stop**: `"estop"` command immediately cuts PWM to `0` and drives configured output pins safe-low until explicit `estop.reset` with `confirm=true`.
- **Hard PWM duty cap**: clamps requested duty cycle to `MAX_DUTY` (`0.85`).
- **No dynamic memory allocation** in the Uno command buffer (fixed 192-byte line buffer suited to 2 KB SRAM).

## Flashing

Open the `.ino` sketch in Arduino IDE 2.x or compile with `arduino-cli`
(open-source):

```sh
arduino-cli compile --fqbn arduino:avr:uno firmware/arduino_uno_bridge
arduino-cli upload  -p /dev/ttyACM0 --fqbn arduino:avr:uno firmware/arduino_uno_bridge
```

```sh
arduino-cli compile --fqbn esp32:esp32:esp32 firmware/esp32_bridge
arduino-cli upload  -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 firmware/esp32_bridge
```

Configure `WIFI_SSID` / `WIFI_PASS` / `AUTH_TOKEN` via a local uncommitted header
or before flashing — never commit real credentials to Git.
