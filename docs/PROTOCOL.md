# POORIA Robotics Protocol v1

## 1. JSON-Lines RPC v1 (TCP & Companion MCU Serial)

One UTF-8 JSON object per line (`\n`, optional `\r\n` tolerated). Maximum
request line length: 64 KiB on host bridge, 192 B on Arduino Uno, 256 B on ESP32.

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

### Supported Operations (`pooria-hw-bridge`)

| Op | Params | Result |
|---|---|---|
| `ping` | `{}` | `{ok, protocol, backend, estop, max_duty, watchdog_ms}` |
| `discover` | `{}` | `{backend, serial_ports, i2c_buses, spi_devices, gpio_chips, pwm_chips, wifi_interfaces, bluetooth_adapters}` |
| `estop` | `{reason}` | `true` (latches E-stop, zeroes PWM, lowers GPIO outputs) |
| `estop.reset` | `{confirm: true}` | `true` |
| `gpio.mode` | `{pin, mode}` | `true` |
| `gpio.write` | `{pin, value}` | `true` (high blocked during E-stop) |
| `gpio.read` | `{pin}` | `Bool` |
| `pwm.open` | `{pin, freq_hz}` | `true` |
| `pwm.duty` | `{pin, duty}` | `Num` (actual clamped duty applied!) |
| `analog.read` | `{pin}` | `Num` (`0.0..1.0`) |
| `analog.write` | `{pin, value}` | `true` |
| `uart.open` | `{path, baud}` | `true` (`/dev/tty*` or `/dev/pts/*` only) |
| `uart.write` | `{path, data}` | `Int` bytes written |
| `uart.read` | `{path, max_bytes, timeout_ms}` | `Text` |
| `uart.close` | `{path}` | `true` |
| `i2c.open` | `{path}` | `true` (`/dev/i2c-*` only) |
| `i2c.scan` | `{path}` | `List[Int]` 7-bit addresses |
| `i2c.write_reg` | `{path, addr, reg, value}` | `true` |
| `i2c.read_reg` | `{path, addr, reg}` | `Int` byte |
| `i2c.read_block` | `{path, addr, reg, count}` | `List[Int]` bytes (`1..64`) |
| `spi.open` | `{path, speed_hz, mode}` | `true` (`/dev/spidev*` only) |
| `spi.transfer` | `{path, tx}` | `List[Int]` RX bytes |
| `tcp.open` | `{host, port, timeout_ms}` | `Int` handle |
| `tcp.send_hex` | `{handle, hex}` | `Int` bytes sent |
| `tcp.recv_hex` | `{handle, max_bytes, timeout_ms}` | lowercase hex `Text` |
| `tcp.close` | `{handle}` | `true` |
| `wifi.status`, `wifi.scan`, `ble.scan` | `{}` / `{timeout_ms}` | Status/lists (sim) or Linux interface probe |
| `sensor.hcsr04`, `stepper.move` | Sensor/stepper params | Sim or `unsupported` on non-RT Linux host |

## 2. Binary CRC-32 Serial Frame (`Bus.frame_encode` / `Bus.frame_decode`)

For noisy serial links between a host and custom MCU firmware:

```
+------+------+--------+--------+------------------+------------+
| 0xAA | 0x55 | len_hi | len_lo | payload (0..4096)| CRC-32 BE  |
+------+------+--------+--------+------------------+------------+
  1 B    1 B     1 B      1 B        N bytes           4 bytes
```

CRC-32 is IEEE 802.3 (`Binary.crc32(payload)`), matching POORIA's standard
library (`"123456789"` -> `0xCBF43926`).
