# Hardware Abstraction Layer (HAL) supporting:
#   - "sim": deterministic, hardware-independent in-memory board backend
#   - "bridge": host-based TCP JSON-lines RPC client for pooria-hw-bridge
use Collections.
use Conversion.
use JSON.
use Net.
use Strings.
use "Core".

type BoardProfile { id as Text, name as Text, mcu_or_soc as Text, logic_voltage_v as Num, max_gpio_pin as Int, adc_bits as Int, adc_ref_v as Num, pwm_max_hz as Int, i2c_buses as Int, spi_buses as Int, uart_ports as Int, has_wifi as Bool, has_ble as Bool, direct_pooria_exec as Bool, support_status as Text }

type HalDevice { backend as Text, profile as BoardProfile, sock as Int, host as Text, port as Int, token as Text, timeout_ms as Int, next_id as Int, connected as Bool, sim_modes as Map[Any, Any], sim_digital as Map[Any, Any], sim_analog_in as Map[Any, Any], sim_analog_out as Map[Any, Any], sim_pwm_freq as Map[Any, Any], sim_pwm_duty as Map[Any, Any], sim_i2c_devs as Map[Any, Any], sim_spi_rx as Map[Any, Any], sim_uart_rx as Map[Any, Any], sim_uart_tx as Map[Any, Any], sim_faults as Map[Any, Any], sim_edge_count as Map[Any, Any], sim_wifi_aps as List[Any], sim_wifi_connected as Text, sim_ble_devs as List[Any], sim_ble_connected as Text, sim_ble_chars as Map[Any, Any], rx_buf as Text, open_buses as Map[Any, Any], last_error as Text }

# Simulated hardware state (used when backend == "sim")
# Tracked hardware handles and telemetry
function profile_sim_generic() as BoardProfile
  return BoardProfile { id: "sim-generic", name: "POORIA Virtual Robotics Board", mcu_or_soc: "Host VM Simulation", logic_voltage_v: 3.3, max_gpio_pin: 39, adc_bits: 12, adc_ref_v: 3.3, pwm_max_hz: 100000, i2c_buses: 2, spi_buses: 2, uart_ports: 3, has_wifi: true, has_ble: true, direct_pooria_exec: false, support_status: "tested-sim" }.
end

function profile_arduino_uno() as BoardProfile
  return BoardProfile { id: "arduino-uno", name: "Arduino Uno R3", mcu_or_soc: "ATmega328P (5V AVR, 16 MHz, 2 KB SRAM)", logic_voltage_v: 5.0, max_gpio_pin: 19, adc_bits: 10, adc_ref_v: 5.0, pwm_max_hz: 980, i2c_buses: 1, spi_buses: 1, uart_ports: 1, has_wifi: false, has_ble: false, direct_pooria_exec: false, support_status: "companion-firmware-untested-hw" }.
end

function profile_esp32() as BoardProfile
  return BoardProfile { id: "esp32-devkit", name: "ESP32 DevKit v1", mcu_or_soc: "ESP32-WROOM-32 (3.3V Dual-Core Xtensa)", logic_voltage_v: 3.3, max_gpio_pin: 39, adc_bits: 12, adc_ref_v: 3.3, pwm_max_hz: 40000, i2c_buses: 2, spi_buses: 2, uart_ports: 3, has_wifi: true, has_ble: true, direct_pooria_exec: false, support_status: "companion-firmware-untested-hw" }.
end

function profile_raspberry_pi() as BoardProfile
  return BoardProfile { id: "raspberry-pi", name: "Raspberry Pi 4 / 5 (Linux)", mcu_or_soc: "Broadcom ARM64 running Linux", logic_voltage_v: 3.3, max_gpio_pin: 27, adc_bits: 0, adc_ref_v: 3.3, pwm_max_hz: 1000000, i2c_buses: 2, spi_buses: 2, uart_ports: 2, has_wifi: true, has_ble: true, direct_pooria_exec: false, support_status: "host-bridge-untested-hw" }.
end

function profile_rp2040() as BoardProfile
  return BoardProfile { id: "rp2040", name: "Raspberry Pi Pico (RP2040)", mcu_or_soc: "Dual ARM Cortex-M0+ (3.3V, 264 KB SRAM)", logic_voltage_v: 3.3, max_gpio_pin: 28, adc_bits: 12, adc_ref_v: 3.3, pwm_max_hz: 125000, i2c_buses: 2, spi_buses: 2, uart_ports: 2, has_wifi: false, has_ble: false, direct_pooria_exec: false, support_status: "planned" }.
end

function new_sim(profile as BoardProfile) as HalDevice
  let aps as List[Any] be [{ "ssid": "POORIA-LAB", "rssi_dbm": -48, "security": "WPA2", "channel": 6 }, { "ssid": "ROBOTICS-BENCH", "rssi_dbm": -62, "security": "WPA3", "channel": 11 }].
  let ble as List[Any] be [{ "address": "AA:BB:CC:DD:EE:01", "name": "POORIA-BOT-01", "rssi_dbm": -55 }, { "address": "AA:BB:CC:DD:EE:02", "name": "ENV-SENSOR-02", "rssi_dbm": -71 }].
  return HalDevice { backend: "sim", profile: profile, sock: -1, host: "", port: 0, token: "", timeout_ms: 1000, next_id: 1, connected: true, sim_modes: {}, sim_digital: {}, sim_analog_in: {}, sim_analog_out: {}, sim_pwm_freq: {}, sim_pwm_duty: {}, sim_i2c_devs: {}, sim_spi_rx: {}, sim_uart_rx: {}, sim_uart_tx: {}, sim_faults: {}, sim_edge_count: {}, sim_wifi_aps: aps, sim_wifi_connected: "", sim_ble_devs: ble, sim_ble_connected: "", sim_ble_chars: {}, rx_buf: "", open_buses: {}, last_error: "" }.
end

function connect_bridge(host as Text, port as Int, token as Text, timeout_ms as Int, profile as BoardProfile) as HalDevice
  if host == "" then
    Core.raise_robotics(Core.ERR_CONFIG, "bridge host must not be empty").
  end
  if port < 1 or port > 65535 then
    Core.raise_robotics(Core.ERR_CONFIG, "bridge port out of range 1..65535").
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
  return HalDevice { backend: "bridge", profile: profile, sock: sock, host: host, port: port, token: token, timeout_ms: timeout_ms, next_id: 1, connected: true, sim_modes: {}, sim_digital: {}, sim_analog_in: {}, sim_analog_out: {}, sim_pwm_freq: {}, sim_pwm_duty: {}, sim_i2c_devs: {}, sim_spi_rx: {}, sim_uart_rx: {}, sim_uart_tx: {}, sim_faults: {}, sim_edge_count: {}, sim_wifi_aps: [], sim_wifi_connected: "", sim_ble_devs: [], sim_ble_connected: "", sim_ble_chars: {}, rx_buf: "", open_buses: {}, last_error: "" }.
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
end

function is_sim(dev as HalDevice) as Bool
  return dev.backend == "sim".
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
      set dev.last_error to e.message.
      if Strings.contains(Strings.lower(e.message), "timed out") then
        Core.raise_robotics(Core.ERR_TIMEOUT, "bridge recv timeout: " + e.message).
      end
      set dev.connected to false.
      Core.raise_robotics(Core.ERR_DISCONNECTED, "bridge recv failed: " + e.message).
    end
    if chunk == "" then
      set dev.connected to false.
      Core.raise_robotics(Core.ERR_DISCONNECTED, "bridge closed connection").
    end
    set dev.rx_buf to dev.rx_buf + chunk.
    if Strings.length(dev.rx_buf) > 1048576 then
      Core.raise_robotics(Core.ERR_PROTOCOL, "bridge response exceeded 1 MiB line cap").
    end
  end
  return "".
end

# Execute a JSON-lines RPC command against pooria-hw-bridge.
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
  attempt
    Net.tcp_send(dev.sock, wire).
  rescue e as Error
    set dev.connected to false.
    set dev.last_error to e.message.
    Core.raise_robotics(Core.ERR_DISCONNECTED, "bridge send failed: " + e.message).
  end
  let line as Text be read_line_buffered(dev).
  let parsed as Any be nil.
  attempt
    set parsed to JSON.parse(line).
  rescue e as Error
    Core.raise_robotics(Core.ERR_PROTOCOL, "invalid JSON from bridge: " + e.message).
  end
  let resp as Map[Any, Any] be Conversion.expect_map(parsed).
  if not Collections.has(resp, "ok") then
    Core.raise_robotics(Core.ERR_PROTOCOL, "bridge response missing ok field").
  end
  let ok as Bool be Conversion.expect_bool(resp["ok"]).
  if not ok then
    let cat as Text be Core.ERR_HARDWARE.
    let msg as Text be "bridge error".
    if Collections.has(resp, "category") then
      set cat to Conversion.expect_text(resp["category"]).
    end
    if Collections.has(resp, "error") then
      set msg to Conversion.expect_text(resp["error"]).
    end
    set dev.last_error to "[" + cat + "] " + msg.
    Core.raise_robotics(cat, msg).
  end
  if Collections.has(resp, "result") then
    return resp["result"].
  end
  return nil.
end

function ping(dev as HalDevice) as Map[Any, Any]
  if is_sim(dev) then
    check_fault(dev, "ping").
    return { "ok": true, "backend": "sim", "protocol": Core.PROTOCOL_VERSION, "board": dev.profile.id }.
  end
  return Conversion.expect_map(rpc_call(dev, "ping", {})).
end

function bridge_estop(dev as HalDevice, reason as Text) as Bool
  if is_sim(dev) then
    let keys as List[Any] be Collections.keys(dev.sim_pwm_duty).
    for k in keys do
      set dev.sim_pwm_duty[k] to 0.0.
    end
    return true.
  end
  let res as Any be rpc_call(dev, "estop", { "reason": reason }).
  return true.
end
