# POORIA Robotics Protocol v1

## 1. JSON-Lines RPC v1 (host TCP bridge)

One UTF-8 JSON object per line (`\n`, optional `\r\n` tolerated). The native
host bridge accepts request lines up to 64 KiB. The companion sketches have
smaller fixed line buffers (192 B on Uno, 256 B on ESP32), but they are not a
complete implementation of this host protocol.

### Request
```json
{"id": 1, "op": "pwm.duty", "token": "<optional>", "params": {"pin": 12, "duty": 0.5}}
```

### Success Response
```json
{"id": 1, "ok": true, "result": 0.5}
```

### Error Response
```json
{"id": 1, "ok": false, "category": "estop", "error": "blocked by estop"}
```

Standard categories: `validation`, `safety`, `estop`, `hardware`, `bus`,
`timeout`, `disconnected`, `protocol`, `unsupported`, `overcurrent`, `limit`,
`configuration`.

The POORIA HAL checks the response ID and required fields. Malformed,
mismatched, or incomplete responses invalidate the bridge connection; a
well-formed error response does not silently become a successful result.

### Host bridge operations

The table describes `native/pooria_hw_bridge.c`, not the companion sketches.
“Sim only” means the operation is implemented by `--sim`; real-mode calls fail
with `unsupported` rather than returning simulated readings.

| Op | Params | Result / availability |
|---|---|---|
| `ping`, `capabilities` | `{}` | Runtime backend, E-stop, limits, and implemented capabilities |
| `discover` | `{}` | Serial, I2C, SPI, GPIO, PWM, Wi-Fi, and Bluetooth interface inventory |
| `estop` | `{reason}` | `true`; latches E-stop and applies the bridge safe-state routine |
| `estop.reset` | `{confirm: true}` | `true`; explicit confirmation required |
| `gpio.mode` | `{pin, mode}` | `true` |
| `gpio.write` | `{pin, value}` | `true` (high blocked during E-stop) |
| `gpio.read` | `{pin}` | `Bool` |
| `gpio.edge_count` | `{pin}` | Sim only; real edge counting requires an event driver |
| `pwm.open` | `{pin, freq_hz}` | `true` |
| `pwm.duty` | `{pin, duty}` | Actual clamped duty applied |
| `analog.read` | `{pin}` | Sim only; real host ADC requires an external/MCU adapter |
| `analog.write` | `{pin, value}` | Sim only; real host DAC is unsupported |
| `uart.open` | `{path, baud}` | `true` (`/dev/tty*` or `/dev/pts/*` only) |
| `uart.write` | `{path, data}` | UTF-8 text bytes written |
| `uart.write_hex` | `{path, hex}` | Binary bytes written |
| `uart.read` | `{path, max_bytes, timeout_ms}` | Text; use the binary API for arbitrary bytes |
| `uart.read_hex` | `{path, max_bytes, timeout_ms}` | Lowercase hex `Text` |
| `uart.close` | `{path}` | `true` |
| `i2c.open` | `{path}` | `true` (`/dev/i2c-*` only) |
| `i2c.scan` | `{path}` | `List[Int]` 7-bit addresses |
| `i2c.write_reg` | `{path, addr, reg, value}` | `true` |
| `i2c.read_reg` | `{path, addr, reg}` | `Int` byte |
| `i2c.read_block` | `{path, addr, reg, count}` | `List[Int]` bytes (`1..64`) |
| `spi.open` | `{path, speed_hz, mode}` | `true` (`/dev/spidev*` only) |
| `spi.transfer` | `{path, tx}` | `List[Int]` RX bytes |
| `tcp.open` | `{host, port, timeout_ms}` | `Int` handle |
| `tcp.send_hex` | `{handle, hex}` | `Int` bytes sent; partial writes fail |
| `tcp.recv_hex` | `{handle, max_bytes, timeout_ms}` | Lowercase hex `Text` |
| `tcp.close` | `{handle}` | `true` |
| `wifi.status`, `wifi.scan`, `wifi.connect`, `wifi.disconnect` | Operation-specific | Sim only; real Wi-Fi driver adapters are not implemented |
| `ble.scan`, `ble.connect`, `ble.write`, `ble.read`, `ble.disconnect` | Operation-specific | Sim only; real BlueZ/GATT adapters are not implemented |
| `sensor.hcsr04`, `stepper.move` | Sensor/stepper params | Sim only; real timing/pulse trains are unsupported |

## Companion MCU serial sketches

The `.ino` files are standalone C++/Arduino examples, not a drop-in backend for
`Hal.connect_bridge`. They currently implement a subset of `ping`, `estop`,
`estop.reset`, GPIO, PWM, and ADC-read handlers, and communicate over USB
serial. They do **not** implement the full operation table, Wi-Fi/BLE, UART,
I2C, SPI, stepper, or HC-SR04 operations.

**No host sketch-to-RPC adapter is implemented.** `Bus.uart_*` is raw serial
I/O; it does not provide JSON request/response matching or buffering.
`Hal.connect_bridge` connects to the native host TCP bridge only. A future
adapter must implement serial framing, request IDs, partial-read buffering,
timeouts, and capability negotiation before the sketches can be used as a HAL
backend.

## 2. Binary CRC-32 Serial Frame (`Bus.frame_encode` / `Bus.frame_decode`)

For noisy serial links between a host and custom MCU firmware:

```
+------+------+--------+--------+------------------+------------+
| 0xAA | 0x55 | len_hi | len_lo | payload (0..4096)| CRC-32 BE  |
+------+------+--------+--------+------------------+------------+
  1 B    1 B     1 B     1 B        N bytes           4 B
```

CRC-32 is IEEE 802.3 (`Binary.crc32(payload)`), matching POORIA's standard
library (`"123456789"` -> `0xCBF43926`).
