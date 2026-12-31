# Architecture

## Upstream POORIA Runtime Findings

Inspected `xpoorib/pooria-language` at commit
`b52ee819d0db11346a1edef8ec707cb721896152` (`pooria 0.1.0`):

| Property | Actual Runtime Capability |
|---|---|
| Compilation target | Custom bytecode (`.pbc`, magic `POBC`) for C11 stack VM |
| Direct MCU compilation | **No** (no AVR/ESP32/ARM bare-metal, C, or LLVM backend) |
| Dynamic C FFI (`dlopen`) | **No** |
| Built-in OS/network natives | `Files` (stdio/locks), `Binary` (endian, CRC-32, hex, base64), `JSON`, `Net` (blocking TCP), `HTTP` (via `curl`), `Web`, `API`, `DB` |
| Built-in hardware natives | **None** (no `termios`, `gpio.h`, `i2c-dev`, `spidev`, sysfs PWM, Wi-Fi, BLE) |
| Raw binary TCP over stock `Net` | `str_new` is length-prefixed, **but** `bin_bytes_str` rejects non-UTF-8 bytes (`>= 0x80`), blocking direct binary protocols like MQTT 3.1.1 in pure stock POORIA |

## Three-Layer Architecture

```
+-------------------------------------------------------------------+
|  User Application / Examples / Tests (.por)                       |
+-------------------------------------------------------------------+
|  POORIA Robotics SDK (src/*.por, stock por 0.1.0)                 |
|  - Control / Kinematics / Motion / Sim                            |
|  - Actuators / Sensors / Gpio / Pwm / Bus                         |
|  - Mqtt (3.1.1 codec) / Iot / Comms / Diagnostics                 |
|  - Safety (limits, slew, watchdog, latched E-stop, fault log)     |
|  - Hal ("sim" in-memory OR "bridge" TCP JSON-lines RPC client)    |
+-----------------------------+-------------------------------------+
                              | TCP JSON-lines RPC v1 (127.0.0.1)
                              v
+-------------------------------------------------------------------+
|  Host Hardware Bridge (native/pooria_hw_bridge.c, C11, zero deps) |
|  - Auth (--token), Watchdog (--watchdog-ms), Hard clamp (--max)   |
|  - POSIX termios UART/PTY  | Linux gpio.h v2  | Linux i2c-dev     |
|  - Linux spidev            | sysfs PWM        | raw-hex TCP relay |
|  - /dev/* & /sys/class/* device discovery                         |
+-------------+--------------------------+--------------------------+
              |                          |
              v                          v
  Raspberry Pi / Linux I/O     Companion MCU Firmware (C++ .ino)
  (GPIO, I2C, SPI, PWM)        Arduino Uno R3 / ESP32 DevKit v1
                               (USB Serial; implemented RPC subset)
```

The companion sketches are not connected to the host HAL by a serial RPC
adapter. `Bus.uart_*` is raw serial I/O; `Hal.connect_bridge` is only the native
host TCP bridge client. See `docs/HARDWARE_INTEGRATION.md` for the missing
adapter and the sketches' implemented subset.

## Optional In-Process Runtime (`integration/`)

Following `xpoorib/pooria-db`, `integration/build.sh` builds an isolated
patched copy of `pooria-language` (`build/por-robotics`) exposing
`RoboticsNative` for in-process `termios` serial, raw-hex TCP, and serial port
discovery when running a separate bridge process is undesired.
