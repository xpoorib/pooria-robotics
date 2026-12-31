# Hardware Abstraction Layer (HAL).
#   - "sim": deterministic, hardware-independent in-memory board backend
#   - "bridge": host-based TCP JSON-lines RPC client for pooria-hw-bridge
#
# backend describes the transport. runtime_backend describes what the peer
# actually reported ("sim" or "host-linux"); it is never inferred from the
# BoardProfile. capabilities describe driver/transport support, not proof that
# a physical device is attached.
use Binary.
use Collections.
use Conversion.
use JSON.
use Net.
use Strings.
use "Core.por".

type BoardProfile { id as Text, name as Text, mcu_or_soc as Text, logic_voltage_v as Num, max_gpio_pin as Int, adc_bits as Int, adc_ref_v as Num, adc_min_pin as Int, adc_max_pin as Int, dac_min_pin as Int, dac_max_pin as Int, pwm_max_hz as Int, i2c_buses as Int, spi_buses as Int, uart_ports as Int, has_wifi as Bool, has_ble as Bool, has_dac as Bool, direct_pooria_exec as Bool, support_status as Text }

type HalDevice { backend as Text, profile as BoardProfile, sock as Int, host as Text, port as Int, token as Text, timeout_ms as Int, next_id as Int, connected as Bool, sim_modes as Map[Any, Any], sim_digital as Map[Any, Any], sim_analog_in as Map[Any, Any], sim_analog_out as Map[Any, Any], sim_pwm_freq as Map[Any, Any], sim_pwm_duty as Map[Any, Any], sim_i2c_devs as Map[Any, Any], sim_spi_rx as Map[Any, Any], sim_uart_rx as Map[Any, Any], sim_uart_tx as Map[Any, Any], sim_faults as Map[Any, Any], sim_edge_count as Map[Any, Any], sim_wifi_aps as List[Any], sim_wifi_connected as Text, sim_ble_devs as List[Any], sim_ble_connected as Text, sim_ble_chars as Map[Any, Any], rx_buf as Text, open_buses as Map[Any, Any], last_error as Text, runtime_backend as Text, capabilities as Map[Any, Any], sim_uart_rx_hex as Map[Any, Any], sim_uart_tx_hex as Map[Any, Any] }

function profile_sim_generic() as BoardProfile
  return BoardProfile { id: "sim-generic", name: "POORIA Virtual Robotics Board", mcu_or_soc: "Host VM Simulation", logic_voltage_v: 3.3, max_gpio_pin: 39, adc_bits: 12, adc_ref_v: 3.3, adc_min_pin: 0, adc_max_pin: 39, dac_min_pin: 0, dac_max_pin: 39, pwm_max_hz: 100000, i2c_buses: 2, spi_buses: 2, uart_ports: 3, has_wifi: true, has_ble: true, has_dac: true, direct_pooria_exec: false, support_status: "tested-sim" }.
end

function profile_arduino_uno() as BoardProfile
  return BoardProfile { id: "arduino-uno", name: "Arduino Uno R3", mcu_or_soc: "ATmega328P (5V AVR, 16 MHz, 2 KB SRAM)", logic_voltage_v: 5.0, max_gpio_pin: 19, adc_bits: 10, adc_ref_v: 5.0, adc_min_pin: 0, adc_max_pin: 5, dac_min_pin: 0, dac_max_pin: -1, pwm_max_hz: 980, i2c_buses: 1, spi_buses: 1, uart_ports: 1, has_wifi: false, has_ble: false, has_dac: false, direct_pooria_exec: false, support_status: "companion-firmware-untested-hw" }.
end

function profile_esp32() as BoardProfile
  return BoardProfile { id: "esp32-devkit", name: "ESP32 DevKit v1", mcu_or_soc: "ESP32-WROOM-32 (3.3V Dual-Core Xtensa)", logic_voltage_v: 3.3, max_gpio_pin: 39, adc_bits: 12, adc_ref_v: 3.3, adc_min_pin: 32, adc_max_pin: 39, dac_min_pin: 25, dac_max_pin: 26, pwm_max_hz: 40000, i2c_buses: 2, spi_buses: 2, uart_ports: 3, has_wifi: true, has_ble: true, has_dac: true, direct_pooria_exec: false, support_status: "companion-firmware-untested-hw" }.
end

function profile_raspberry_pi() as BoardProfile
  return BoardProfile { id: "raspberry-pi", name: "Raspberry Pi 4 / 5 (Linux)", mcu_or_soc: "Broadcom ARM64 running Linux", logic_voltage_v: 3.3, max_gpio_pin: 27, adc_bits: 0, adc_ref_v: 3.3, adc_min_pin: 0, adc_max_pin: -1, dac_min_pin: 0, dac_max_pin: -1, pwm_max_hz: 1000000, i2c_buses: 2, spi_buses: 2, uart_ports: 2, has_wifi: true, has_ble: true, has_dac: false, direct_pooria_exec: false, support_status: "host-bridge-untested-hw" }.
end

function profile_rp2040() as BoardProfile
  return BoardProfile { id: "rp2040", name: "Raspberry Pi Pico (RP2040)", mcu_or_soc: "Dual ARM Cortex-M0+ (3.3V, 264 KB SRAM)", logic_voltage_v: 3.3, max_gpio_pin: 28, adc_bits: 12, adc_ref_v: 3.3, adc_min_pin: 26, adc_max_pin: 28, dac_min_pin: 0, dac_max_pin: -1, pwm_max_hz: 125000, i2c_buses: 2, spi_buses: 2, uart_ports: 2, has_wifi: false, has_ble: false, has_dac: false, direct_pooria_exec: false, support_status: "planned" }.
end

function sim_capabilities(profile as BoardProfile) as Map[Any, Any]
  return { "gpio": true, "gpio_edge_count": true, "pwm": true, "adc": profile.adc_bits > 0, "dac": profile.has_dac, "uart": true, "uart_hex": true, "i2c": true, "spi": true, "stepper": true, "hcsr04": true, "wifi_scan": profile.has_wifi, "wifi_status": profile.has_wifi, "wifi_connect": profile.has_wifi, "wifi_disconnect": profile.has_wifi, "ble_scan": profile.has_ble, "ble_connect": profile.has_ble, "ble_gatt": profile.has_ble, "ble_disconnect": profile.has_ble, "tcp": true, "discover": true }.
end

function new_sim(profile as BoardProfile) as HalDevice
  let aps as List[Any] be [{ "ssid": "POORIA-LAB", "rssi_dbm": -48, "security": "WPA2", "channel": 6 }, { "ssid": "ROBOTICS-BENCH", "rssi_dbm": -62, "security": "WPA3", "channel": 11 }].
  let ble as List[Any] be [{ "address": "AA:BB:CC:DD:EE:01", "name": "POORIA-BOT-01", "rssi_dbm": -55 }, { "address": "AA:BB:CC:DD:EE:02", "name": "ENV-SENSOR-02", "rssi_dbm": -71 }].
  return HalDevice { backend: "sim", profile: profile, sock: -1, host: "", port: 0, token: "", timeout_ms: 1000, next_id: 1, connected: true, sim_modes: {}, sim_digital: {}, sim_analog_in: {}, sim_analog_out: {}, sim_pwm_freq: {}, sim_pwm_duty: {}, sim_i2c_devs: {}, sim_spi_rx: {}, sim_uart_rx: {}, sim_uart_tx: {}, sim_faults: {}, sim_edge_count: {}, sim_wifi_aps: aps, sim_wifi_connected: "", sim_ble_devs: ble, sim_ble_connected: "", sim_ble_chars: {}, rx_buf: "", open_buses: {}, last_error: "", runtime_backend: "sim", capabilities: sim_capabilities(profile), sim_uart_rx_hex: {}, sim_uart_tx_hex: {} }.
end

function invalidate_bridge(dev as HalDevice, message as Text) as Void
  set dev.last_error to message.
  if dev.backend == "bridge" and dev.sock > 0 then
    attempt
      Net.tcp_close(dev.sock).
    # The original error is more useful than a secondary close error.
    rescue e as Error
    end
  end
  set dev.connected to false.
  set dev.sock to -1.
  set dev.rx_buf to "".
end

function close(dev as HalDevice) as Void
  if dev.backend == "bridge" and dev.connected and dev.sock > 0 then
    attempt
      Net.tcp_close(dev.sock).
    rescue e as Error
      set dev.last_error to e.message.
    end
  end
  set dev.connected to false.
  set dev.sock to -1.
  set dev.rx_buf to "".
end

function is_sim(dev as HalDevice) as Bool
  return dev.backend == "sim".
end

# True for either the in-memory simulator or a bridge explicitly running
# with --sim. This is deliberately separate from is_sim (transport choice).
function is_virtual(dev as HalDevice) as Bool
  return dev.backend == "sim" or dev.runtime_backend == "sim".
end

function require_real_hardware(dev as HalDevice) as Void
  if not dev.connected then
    Core.raise_robotics(Core.ERR_DISCONNECTED, "real hardware requires a connected backend").
  end
  if dev.backend == "sim" or dev.runtime_backend == "sim" then
    Core.raise_robotics(Core.ERR_UNSUPPORTED, "the selected backend is simulated; no physical I/O was performed").
  end
  if dev.runtime_backend == "unknown" then
    Core.raise_robotics(Core.ERR_CONFIG, "bridge handshake has not established a real runtime backend").
  end
end

# Fail closed when a peer does not advertise a required driver/transport.
function require_capability(dev as HalDevice, capability as Text) as Void
  if not Collections.has(dev.capabilities, capability) then
    Core.raise_robotics(Core.ERR_UNSUPPORTED, "backend did not report capability: " + capability).
  end
  let supported as Bool be Conversion.expect_bool(dev.capabilities[capability]).
  if not supported then
    Core.raise_robotics(Core.ERR_UNSUPPORTED, "capability is not implemented by this backend: " + capability).
  end
end

function device_status(dev as HalDevice) as Map[Any, Any]
  return { "transport": dev.backend, "runtime_backend": dev.runtime_backend, "simulated": is_virtual(dev), "connected": dev.connected, "board": dev.profile.id, "profile_status": dev.profile.support_status, "capabilities": dev.capabilities, "last_error": dev.last_error }.
end

# Fault injection for hardware-independent simulation testing.
function inject_fault(dev as HalDevice, key as Text, category as Text, message as Text) as Void
  set dev.sim_faults[key] to { "category": category, "message": message }.
end

function clear_fault(dev as HalDevice, key as Text) as Void
  Collections.remove(dev.sim_faults, key).
end

function check_fault(dev as HalDevice, key as Text) as Void
  if Collections.has(dev.sim_faults, key) then
    let info as Map[Any, Any] be Conversion.expect_map(dev.sim_faults[key]).
    let cat as Text be Conversion.expect_text(info["category"]).
    let msg as Text be Conversion.expect_text(info["message"]).
    set dev.last_error to "[" + cat + "] " + msg.
    Core.raise_robotics(cat, msg).
  end
  if Collections.has(dev.sim_faults, "*") then
    let info as Map[Any, Any] be Conversion.expect_map(dev.sim_faults["*"]).
    let cat as Text be Conversion.expect_text(info["category"]).
    let msg as Text be Conversion.expect_text(info["message"]).
    set dev.last_error to "[" + cat + "] " + msg.
    Core.raise_robotics(cat, msg).
  end
end

function read_line_buffered(dev as HalDevice) as Text
  while true do
    let nl as Int be Strings.find(dev.rx_buf, "\n").
    if nl >= 0 then
      let line as Text be Strings.slice(dev.rx_buf, 0, nl).
      set dev.rx_buf to Strings.slice(dev.rx_buf, nl + 1, Strings.length(dev.rx_buf)).
      return Strings.trim(line).
    end
    let chunk as Text be "".
    attempt
      set chunk to Net.tcp_recv(dev.sock, 4096, dev.timeout_ms).
    rescue e as Error
      let message as Text be e.message.
      if Strings.contains(Strings.lower(message), "timed out") or Strings.contains(Strings.lower(message), "timeout") then
        invalidate_bridge(dev, message).
        Core.raise_robotics(Core.ERR_TIMEOUT, "bridge recv timeout: " + message).
      end
      invalidate_bridge(dev, message).
      Core.raise_robotics(Core.ERR_DISCONNECTED, "bridge recv failed: " + message).
    end
    if chunk == "" then
      invalidate_bridge(dev, "bridge closed connection").
      Core.raise_robotics(Core.ERR_DISCONNECTED, "bridge closed connection").
    end
    set dev.rx_buf to dev.rx_buf + chunk.
    if Strings.length(dev.rx_buf) > 1048576 then
      invalidate_bridge(dev, "bridge response exceeded 1 MiB line cap").
      Core.raise_robotics(Core.ERR_PROTOCOL, "bridge response exceeded 1 MiB line cap").
    end
  end
  return "".
end

# Execute one synchronous JSON-lines RPC. A timeout or malformed/mismatched
# response invalidates the socket: a late reply must never satisfy a later call.
function rpc_call(dev as HalDevice, op as Text, params as Map[Any, Any]) as Any
  if not dev.connected or dev.sock <= 0 then
    Core.raise_robotics(Core.ERR_DISCONNECTED, "bridge is not connected").
  end
  let req_id as Int be dev.next_id.
  set dev.next_id to req_id + 1.
  let payload as Map[Any, Any] be { "id": req_id, "op": op, "params": params }.
  if dev.token != "" then
    set payload["token"] to dev.token.
  end
  let wire as Text be JSON.stringify(payload) + "\n".
  let sent as Int be -1.
  attempt
    set sent to Net.tcp_send(dev.sock, wire).
  rescue e as Error
    invalidate_bridge(dev, e.message).
    Core.raise_robotics(Core.ERR_DISCONNECTED, "bridge send failed: " + e.message).
  end
  let expected as Int be len(Binary.str_bytes(wire)).
  if sent != expected then
    invalidate_bridge(dev, "short bridge write").
    Core.raise_robotics(Core.ERR_DISCONNECTED, "bridge send was incomplete").
  end
  let line as Text be read_line_buffered(dev).
  let resp as Map[Any, Any] be {}.
  let ok as Bool be false.
  let cat as Text be Core.ERR_HARDWARE.
  let msg as Text be "bridge error".
  # All dynamic response conversions are inside this guard. A type error or
  # missing field invalidates the socket instead of leaking a late response
  # into the next request. A well-formed ok=false response is not a transport
  # failure and leaves the socket synchronized for the caller to handle.
  attempt
    let parsed as Any be JSON.parse(line).
    set resp to Conversion.expect_map(parsed).
    if not Collections.has(resp, "id") or not Collections.has(resp, "ok") then
      Core.raise_robotics(Core.ERR_PROTOCOL, "bridge response missing id/ok").
    end
    let resp_id as Int be Conversion.expect_int(resp["id"]).
    if resp_id != req_id then
      Core.raise_robotics(Core.ERR_PROTOCOL, "bridge response id does not match request").
    end
    set ok to Conversion.expect_bool(resp["ok"]).
    if not ok then
      if Collections.has(resp, "category") then
        set cat to Conversion.expect_text(resp["category"]).
      end
      if Collections.has(resp, "error") then
        set msg to Conversion.expect_text(resp["error"]).
      end
    else if not Collections.has(resp, "result") then
      Core.raise_robotics(Core.ERR_PROTOCOL, "bridge success response missing result").
    end
  rescue e as Error
    invalidate_bridge(dev, e.message).
    Core.raise_robotics(Core.ERR_PROTOCOL, "invalid bridge response: " + e.message).
  end
  if not ok then
    set dev.last_error to "[" + cat + "] " + msg.
    Core.raise_robotics(cat, msg).
  end
  return resp["result"].
end

function ping(dev as HalDevice) as Map[Any, Any]
  if is_sim(dev) then
    check_fault(dev, "ping").
    return { "ok": true, "backend": "sim", "protocol": Core.PROTOCOL_VERSION, "board": dev.profile.id, "estop": false, "capabilities": dev.capabilities }.
  end
  let pong_value as Any be rpc_call(dev, "ping", {}).
  let pong as Map[Any, Any] be {}.
  attempt
    set pong to Conversion.expect_map(pong_value).
    if not Collections.has(pong, "backend") or not Collections.has(pong, "capabilities") then
      Core.raise_robotics(Core.ERR_PROTOCOL, "bridge ping missing backend/capabilities").
    end
    let backend as Text be Conversion.expect_text(pong["backend"]).
    if backend != "sim" and backend != "host-linux" then
      Core.raise_robotics(Core.ERR_CONFIG, "unknown bridge runtime backend: " + backend).
    end
    set dev.runtime_backend to backend.
    set dev.capabilities to Conversion.expect_map(pong["capabilities"]).
  rescue e as Error
    invalidate_bridge(dev, e.message).
    Core.raise_robotics(Core.ERR_PROTOCOL, "invalid bridge ping response: " + e.message).
  end
  return pong.
end

# Complete the handshake before returning a bridge device. Planned profiles
# are declarations only and cannot make an unimplemented board functional.
function connect_bridge(host as Text, port as Int, token as Text, timeout_ms as Int, profile as BoardProfile) as HalDevice
  if host == "" then
    Core.raise_robotics(Core.ERR_CONFIG, "bridge host must not be empty").
  end
  if port < 1 or port > 65535 then
    Core.raise_robotics(Core.ERR_CONFIG, "bridge port out of range 1..65535").
  end
  if profile.support_status == "planned" then
    Core.raise_robotics(Core.ERR_CONFIG, profile.name + " has no implemented execution backend").
  end
  if timeout_ms < 50 then
    set timeout_ms to 50.
  end
  let sock as Int be -1.
  attempt
    set sock to Net.tcp_connect(host, port, timeout_ms).
  rescue e as Error
    Core.raise_robotics(Core.ERR_DISCONNECTED, "failed to connect to pooria-hw-bridge at " + host + ":" + to_text(port) + ": " + e.message).
  end
  let dev be HalDevice { backend: "bridge", profile: profile, sock: sock, host: host, port: port, token: token, timeout_ms: timeout_ms, next_id: 1, connected: true, sim_modes: {}, sim_digital: {}, sim_analog_in: {}, sim_analog_out: {}, sim_pwm_freq: {}, sim_pwm_duty: {}, sim_i2c_devs: {}, sim_spi_rx: {}, sim_uart_rx: {}, sim_uart_tx: {}, sim_faults: {}, sim_edge_count: {}, sim_wifi_aps: [], sim_wifi_connected: "", sim_ble_devs: [], sim_ble_connected: "", sim_ble_chars: {}, rx_buf: "", open_buses: {}, last_error: "", runtime_backend: "unknown", capabilities: {}, sim_uart_rx_hex: {}, sim_uart_tx_hex: {} }.
  attempt
    ping(dev).
  rescue e as Error
    close(dev).
    Core.raise_robotics(Core.ERR_DISCONNECTED, "bridge handshake failed: " + e.message).
  end
  return dev.
end

function bridge_estop(dev as HalDevice, reason as Text) as Bool
  if is_sim(dev) then
    let keys as List[Any] be Collections.keys(dev.sim_pwm_duty).
    for k in keys do
      set dev.sim_pwm_duty[k] to 0.0.
    end
    let pins as List[Any] be Collections.keys(dev.sim_digital).
    for p in pins do
      set dev.sim_digital[p] to false.
    end
    return true.
  end
  rpc_call(dev, "estop", { "reason": reason }).
  return true.
end
