# Companion Microcontroller Firmware

**Important honesty note:** POORIA 0.1.0 (`xpoorib/pooria-language`) compiles to
custom bytecode (`.pbc`) executed by a C11 desktop/POSIX virtual machine. It
does **not** compile to AVR, Xtensa, RISC-V bare metal, or Cortex-M binaries.

The microcontrollers therefore run lightweight, open-source **C++/Arduino
companion sketches** that speak a subset of the POORIA Robotics JSON-lines RPC
protocol over **USB Serial (115200 8N1)**. The ESP32 sketch currently uses
USB Serial only and does not implement a Wi-Fi TCP listener; Wi-Fi and BLE RPC
operations are not implemented by either sketch.

| Sketch | Target Board | Transport | Status |
|---|---|---|---|
| `arduino_uno_bridge/arduino_uno_bridge.ino` | Arduino Uno R3 (ATmega328P, 5V) | USB Serial 115200 8N1 | Written; **untested on physical hardware in CI** |
| `esp32_bridge/esp32_bridge.ino` | ESP32 DevKit v1 (3.3V) | USB Serial 115200 8N1 | Written; **untested on physical hardware in CI** |

## Implemented subset and missing adapter

The reviewed sketches contain handlers for ping, E-stop/reset, GPIO mode/read/
write, PWM, and ADC read (with board-specific pin restrictions). They do not
implement the full host bridge operation set, UART, I2C, SPI, stepper, HC-SR04,
Wi-Fi, BLE, or DAC output.

**No host sketch-to-RPC adapter is implemented.** `Bus.uart_*` provides raw
serial I/O only; it does not match JSON request IDs, buffer complete responses,
or negotiate capabilities. `Hal.connect_bridge` is for the native host TCP
bridge, not for these serial sketches. A future adapter must implement serial
framing, request/response matching, partial-read buffering, timeouts, and
capability negotiation.

## Safety features in the sketches

- **Software idle watchdog**: the sketch zeroes its PWM outputs if no valid
  command arrives within `WATCHDOG_MS` (default `500 ms` on Uno, `1000 ms` on
  ESP32). This is not a hardware watchdog.
- **Latched E-stop**: `"estop"` cuts the PWM outputs used by the sketch and
  requires explicit `"estop.reset"` with `confirm=true` to clear it. It is not
  a substitute for a physical power-cutting E-stop.
- **Hard PWM duty cap**: clamps requested duty cycle to `MAX_DUTY` (`0.85`).
- **Fixed-size Uno command buffer**: a 192-byte line buffer suited to the
  ATmega328P's 2 KB SRAM.

These behaviors have not been validated on physical boards. Bench validation
must include every output pin and an independent hardware E-stop before real
actuator use.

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

No Wi-Fi credentials or authentication token are used by the reviewed serial
sketches. Do not commit real credentials to Git.
