# Bus communication module: Serial/UART, I2C, and SPI over HAL.
# Includes CRC-32 framed binary packets for reliable MCU links.
use Binary.
use Collections.
use Conversion.
use Strings.
use "Core".
use "Hal".

type UartPort { dev as HalDevice, port_path as Text, baud as Int, is_open as Bool }

type I2cBus { dev as HalDevice, bus_path as Text, is_open as Bool }

type SpiBus { dev as HalDevice, dev_path as Text, speed_hz as Int, mode as Int, bits_per_word as Int, is_open as Bool }

# --- Serial / UART ------------------------------------------------------
function valid_baud(baud as Int) as Bool
  let allowed as List[Any] be [300, 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600].
  for b in allowed do
    if Conversion.expect_int(b) == baud then
      return true.
    end
  end
  return false.
end

function uart_open(dev as HalDevice, port_path as Text, baud as Int) as UartPort
  if not valid_baud(baud) then
    Core.raise_robotics(Core.ERR_VALIDATION, "unsupported baud rate: " + to_text(baud)).
  end
  if not Core.safe_device_path(port_path) then
    Core.raise_robotics(Core.ERR_VALIDATION, "unsafe serial port path: " + port_path).
  end
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "uart:" + port_path).
    if not Collections.has(dev.sim_uart_rx, port_path) then
      set dev.sim_uart_rx[port_path] to "".
    end
    if not Collections.has(dev.sim_uart_tx, port_path) then
      set dev.sim_uart_tx[port_path] to "".
    end
  else
    Hal.rpc_call(dev, "uart.open", { "path": port_path, "baud": baud }).
  end
  return UartPort { dev: dev, port_path: port_path, baud: baud, is_open: true }.
end

function uart_write(u as UartPort, data as Text) as Int
  if not u.is_open then
    Core.raise_robotics(Core.ERR_BUS, "UART port is closed: " + u.port_path).
  end
  if Hal.is_sim(u.dev) then
    Hal.check_fault(u.dev, "uart:" + u.port_path).
    let prev as Text be Conversion.expect_text(u.dev.sim_uart_tx[u.port_path]).
    set u.dev.sim_uart_tx[u.port_path] to prev + data.
    return Strings.length(data).
  end
  let res as Any be Hal.rpc_call(u.dev, "uart.write", { "path": u.port_path, "data": data }).
  return Conversion.expect_int(res).
end

function uart_read(u as UartPort, max_bytes as Int, timeout_ms as Int) as Text
  if not u.is_open then
    Core.raise_robotics(Core.ERR_BUS, "UART port is closed: " + u.port_path).
  end
  if max_bytes < 1 or max_bytes > 65536 then
    Core.raise_robotics(Core.ERR_VALIDATION, "uart max_bytes out of range 1..65536").
  end
  if Hal.is_sim(u.dev) then
    Hal.check_fault(u.dev, "uart:" + u.port_path).
    let cur as Text be Conversion.expect_text(u.dev.sim_uart_rx[u.port_path]).
    if cur == "" then
      return "".
    end
    let take as Int be max_bytes.
    if Strings.length(cur) < take then
      set take to Strings.length(cur).
    end
    let out as Text be Strings.slice(cur, 0, take).
    set u.dev.sim_uart_rx[u.port_path] to Strings.slice(cur, take, Strings.length(cur)).
    return out.
  end
  let res as Any be Hal.rpc_call(u.dev, "uart.read", { "path": u.port_path, "max_bytes": max_bytes, "timeout_ms": timeout_ms }).
  return Conversion.expect_text(res).
end

function uart_write_line(u as UartPort, line as Text) as Int
  return uart_write(u, line + "\n").
end

function uart_close(u as UartPort) as Void
  if not u.is_open then
    return.
  end
  if not Hal.is_sim(u.dev) then
    Hal.rpc_call(u.dev, "uart.close", { "path": u.port_path }).
  end
  set u.is_open to false.
end

function sim_uart_feed(dev as HalDevice, port_path as Text, data as Text) as Void
  let prev as Text be "".
  if Collections.has(dev.sim_uart_rx, port_path) then
    set prev to Conversion.expect_text(dev.sim_uart_rx[port_path]).
  end
  set dev.sim_uart_rx[port_path] to prev + data.
end

function sim_uart_drain_tx(dev as HalDevice, port_path as Text) as Text
  if not Collections.has(dev.sim_uart_tx, port_path) then
    return "".
  end
  let out as Text be Conversion.expect_text(dev.sim_uart_tx[port_path]).
  set dev.sim_uart_tx[port_path] to "".
  return out.
end

# CRC-32 framed binary packet: [0xAA, 0x55, len_hi, len_lo, ...payload, crc32_be(4)].
function frame_encode(payload as List[Any]) as List[Any]
  let n as Int be len(payload).
  if n > 4096 then
    Core.raise_robotics(Core.ERR_PROTOCOL, "frame payload exceeds 4096 bytes").
  end
  let frame as List[Any] be [170, 85].
  let len_bytes as List[Any] be Binary.encode_int(n, 2, false, false).
  set frame to Binary.concat(frame, len_bytes).
  set frame to Binary.concat(frame, payload).
  let crc as Int be Binary.crc32(payload).
  let crc_bytes as List[Any] be Binary.encode_int(crc, 4, false, false).
  return Binary.concat(frame, crc_bytes).
end

function frame_decode(frame as List[Any]) as Map[Any, Any]
  let total as Int be len(frame).
  if total < 8 then
    return Core.err_result(Core.ERR_PROTOCOL, "frame too short").
  end
  if Conversion.expect_int(frame[0]) != 170 or Conversion.expect_int(frame[1]) != 85 then
    return Core.err_result(Core.ERR_PROTOCOL, "invalid frame sync header").
  end
  let plen as Int be Binary.decode_int(frame, 2, 2, false, false).
  if total != 8 + plen then
    return Core.err_result(Core.ERR_PROTOCOL, "frame length mismatch").
  end
  let payload as List[Any] be Binary.slice(frame, 4, plen).
  let got_crc as Int be Binary.decode_int(frame, 4 + plen, 4, false, false).
  let exp_crc as Int be Binary.crc32(payload).
  if got_crc != exp_crc then
    return Core.err_result(Core.ERR_PROTOCOL, "CRC-32 checksum mismatch").
  end
  return Core.ok_result(payload).
end

# --- I2C ----------------------------------------------------------------
function i2c_open(dev as HalDevice, bus_path as Text) as I2cBus
  if not Core.safe_device_path(bus_path) then
    Core.raise_robotics(Core.ERR_VALIDATION, "unsafe I2C bus path: " + bus_path).
  end
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "i2c:" + bus_path).
  else
    Hal.rpc_call(dev, "i2c.open", { "path": bus_path }).
  end
  return I2cBus { dev: dev, bus_path: bus_path, is_open: true }.
end

function sim_i2c_attach(dev as HalDevice, addr as Int, regs as Map[Any, Any]) as Void
  Core.require_i2c_addr(addr).
  set dev.sim_i2c_devs[to_text(addr)] to regs.
end

function i2c_scan(bus as I2cBus) as List[Any]
  if not bus.is_open then
    Core.raise_robotics(Core.ERR_BUS, "I2C bus closed").
  end
  if Hal.is_sim(bus.dev) then
    Hal.check_fault(bus.dev, "i2c:" + bus.bus_path).
    let found as List[Any] be [].
    let keys as List[Any] be Collections.keys(bus.dev.sim_i2c_devs).
    for k in keys do
      Collections.push(found, to_int(Conversion.expect_text(k))).
    end
    Collections.sort(found).
    return found.
  end
  return Conversion.expect_list(Hal.rpc_call(bus.dev, "i2c.scan", { "path": bus.bus_path })).
end

function i2c_write_reg(bus as I2cBus, addr as Int, reg as Int, value as Int) as Void
  Core.require_i2c_addr(addr).
  Core.require_byte(reg).
  Core.require_byte(value).
  if not bus.is_open then
    Core.raise_robotics(Core.ERR_BUS, "I2C bus closed").
  end
  if Hal.is_sim(bus.dev) then
    Hal.check_fault(bus.dev, "i2c:" + to_text(addr)).
    let ak as Text be to_text(addr).
    if not Collections.has(bus.dev.sim_i2c_devs, ak) then
      Core.raise_robotics(Core.ERR_BUS, "I2C NACK at address " + ak).
    end
    let regs as Map[Any, Any] be Conversion.expect_map(bus.dev.sim_i2c_devs[ak]).
    set regs[to_text(reg)] to value.
    return.
  end
  Hal.rpc_call(bus.dev, "i2c.write_reg", { "path": bus.bus_path, "addr": addr, "reg": reg, "value": value }).
end

function i2c_read_reg(bus as I2cBus, addr as Int, reg as Int) as Int
  Core.require_i2c_addr(addr).
  Core.require_byte(reg).
  if not bus.is_open then
    Core.raise_robotics(Core.ERR_BUS, "I2C bus closed").
  end
  if Hal.is_sim(bus.dev) then
    Hal.check_fault(bus.dev, "i2c:" + to_text(addr)).
    let ak as Text be to_text(addr).
    if not Collections.has(bus.dev.sim_i2c_devs, ak) then
      Core.raise_robotics(Core.ERR_BUS, "I2C NACK at address " + ak).
    end
    let regs as Map[Any, Any] be Conversion.expect_map(bus.dev.sim_i2c_devs[ak]).
    let rk as Text be to_text(reg).
    if not Collections.has(regs, rk) then
      return 0.
    end
    return Core.require_byte(Conversion.expect_int(regs[rk])).
  end
  return Conversion.expect_int(Hal.rpc_call(bus.dev, "i2c.read_reg", { "path": bus.bus_path, "addr": addr, "reg": reg })).
end

function i2c_read_block(bus as I2cBus, addr as Int, reg as Int, count as Int) as List[Any]
  Core.require_i2c_addr(addr).
  Core.require_byte(reg).
  if count < 1 or count > 64 then
    Core.raise_robotics(Core.ERR_VALIDATION, "I2C block count must be 1..64").
  end
  if Hal.is_sim(bus.dev) then
    let out as List[Any] be [].
    for i from 0 to count - 1 do
      Collections.push(out, i2c_read_reg(bus, addr, (reg + i) % 256)).
    end
    return out.
  end
  return Conversion.expect_list(Hal.rpc_call(bus.dev, "i2c.read_block", { "path": bus.bus_path, "addr": addr, "reg": reg, "count": count })).
end

# --- SPI ----------------------------------------------------------------
function spi_open(dev as HalDevice, dev_path as Text, speed_hz as Int, mode as Int) as SpiBus
  if not Core.safe_device_path(dev_path) then
    Core.raise_robotics(Core.ERR_VALIDATION, "unsafe SPI path: " + dev_path).
  end
  if mode < 0 or mode > 3 then
    Core.raise_robotics(Core.ERR_VALIDATION, "SPI mode must be 0..3").
  end
  if speed_hz < 1000 or speed_hz > 50000000 then
    Core.raise_robotics(Core.ERR_VALIDATION, "SPI speed_hz out of safe bounds").
  end
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "spi:" + dev_path).
  else
    Hal.rpc_call(dev, "spi.open", { "path": dev_path, "speed_hz": speed_hz, "mode": mode }).
  end
  return SpiBus { dev: dev, dev_path: dev_path, speed_hz: speed_hz, mode: mode, bits_per_word: 8, is_open: true }.
end

function sim_spi_set_response(dev as HalDevice, dev_path as Text, rx_bytes as List[Any]) as Void
  set dev.sim_spi_rx[dev_path] to rx_bytes.
end

function spi_transfer(spi as SpiBus, tx_bytes as List[Any]) as List[Any]
  if not spi.is_open then
    Core.raise_robotics(Core.ERR_BUS, "SPI bus closed").
  end
  let n as Int be len(tx_bytes).
  if n < 1 or n > 4096 then
    Core.raise_robotics(Core.ERR_VALIDATION, "SPI transfer length must be 1..4096").
  end
  for b in tx_bytes do
    Core.require_byte(Conversion.expect_int(b)).
  end
  if Hal.is_sim(spi.dev) then
    Hal.check_fault(spi.dev, "spi:" + spi.dev_path).
    if Collections.has(spi.dev.sim_spi_rx, spi.dev_path) then
      let preset as List[Any] be Conversion.expect_list(spi.dev.sim_spi_rx[spi.dev_path]).
      let out as List[Any] be [].
      for i from 0 to n - 1 do
        if i < len(preset) then
          Collections.push(out, preset[i]).
        else
          Collections.push(out, 0).
        end
      end
      return out.
    end
    # Default loopback when no custom slave response is attached.
    return Binary.copy(tx_bytes).
  end
  let res as Any be Hal.rpc_call(spi.dev, "spi.transfer", { "path": spi.dev_path, "tx": tx_bytes }).
  return Conversion.expect_list(res).
end
