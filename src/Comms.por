# Communications module: Wi-Fi and Bluetooth/BLE management over HAL.
# The in-memory backend can model these operations. A bridge must advertise
# each operation it actually implements; board hardware capabilities alone do
# not authorize a real Wi-Fi/BLE RPC.
use Binary.
use Collections.
use Conversion.
use Strings.
use "Core.por".
use "Hal.por".

# --- Wi-Fi --------------------------------------------------------------
function wifi_scan(dev as HalDevice) as List[Any]
  Hal.require_capability(dev, "wifi_scan").
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "wifi:scan").
    return dev.sim_wifi_aps.
  end
  return Conversion.expect_list(Hal.rpc_call(dev, "wifi.scan", {})).
end

function wifi_status(dev as HalDevice) as Map[Any, Any]
  Hal.require_capability(dev, "wifi_status").
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "wifi:status").
    return { "supported": true, "connected": dev.sim_wifi_connected != "", "ssid": dev.sim_wifi_connected, "backend": "sim" }.
  end
  return Conversion.expect_map(Hal.rpc_call(dev, "wifi.status", {})).
end

function wifi_connect(dev as HalDevice, ssid as Text, psk as Text) as Map[Any, Any]
  if ssid == "" or len(Binary.str_bytes(ssid)) > 32 then
    return Core.err_result(Core.ERR_VALIDATION, "Wi-Fi SSID must be 1..32 UTF-8 bytes").
  end
  Hal.require_capability(dev, "wifi_connect").
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "wifi:connect").
    for ap in dev.sim_wifi_aps do
      let m as Map[Any, Any] be Conversion.expect_map(ap).
      if Conversion.expect_text(m["ssid"]) == ssid then
        set dev.sim_wifi_connected to ssid.
        return Core.ok_result({ "connected": true, "ssid": ssid, "backend": "sim" }).
      end
    end
    return Core.err_result(Core.ERR_HARDWARE, "SSID not found in simulated scan: " + ssid).
  end
  let res as Map[Any, Any] be Conversion.expect_map(Hal.rpc_call(dev, "wifi.connect", { "ssid": ssid, "psk": psk })).
  if not Collections.has(res, "connected") then
    Core.raise_robotics(Core.ERR_PROTOCOL, "wifi.connect response missing connected field").
  end
  Conversion.expect_bool(res["connected"]).
  return Core.ok_result(res).
end

function wifi_disconnect(dev as HalDevice) as Void
  Hal.require_capability(dev, "wifi_disconnect").
  if Hal.is_sim(dev) then
    set dev.sim_wifi_connected to "".
    return.
  end
  Hal.rpc_call(dev, "wifi.disconnect", {}).
end

# --- Bluetooth / BLE ----------------------------------------------------
function ble_scan(dev as HalDevice, timeout_ms as Int) as List[Any]
  if timeout_ms < 100 or timeout_ms > 30000 then
    Core.raise_robotics(Core.ERR_VALIDATION, "BLE scan timeout_ms must be 100..30000").
  end
  Hal.require_capability(dev, "ble_scan").
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "ble:scan").
    return dev.sim_ble_devs.
  end
  return Conversion.expect_list(Hal.rpc_call(dev, "ble.scan", { "timeout_ms": timeout_ms })).
end

function ble_connect(dev as HalDevice, address as Text) as Map[Any, Any]
  if address == "" or Strings.length(address) > 32 then
    return Core.err_result(Core.ERR_VALIDATION, "invalid BLE address").
  end
  Hal.require_capability(dev, "ble_connect").
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "ble:connect").
    for d in dev.sim_ble_devs do
      let m as Map[Any, Any] be Conversion.expect_map(d).
      if Conversion.expect_text(m["address"]) == address then
        set dev.sim_ble_connected to address.
        return Core.ok_result({ "connected": true, "address": address, "backend": "sim" }).
      end
    end
    return Core.err_result(Core.ERR_HARDWARE, "BLE device not found: " + address).
  end
  let res as Map[Any, Any] be Conversion.expect_map(Hal.rpc_call(dev, "ble.connect", { "address": address })).
  if not Collections.has(res, "connected") then
    Core.raise_robotics(Core.ERR_PROTOCOL, "ble.connect response missing connected field").
  end
  Conversion.expect_bool(res["connected"]).
  return Core.ok_result(res).
end

function ble_write(dev as HalDevice, char_uuid as Text, payload_hex as Text) as Void
  if char_uuid == "" then
    Core.raise_robotics(Core.ERR_VALIDATION, "BLE characteristic UUID required").
  end
  # Validate hex before sending it to a backend; Binary.from_hex is strict.
  Binary.from_hex(payload_hex).
  Hal.require_capability(dev, "ble_gatt").
  if Hal.is_sim(dev) then
    if dev.sim_ble_connected == "" then
      Core.raise_robotics(Core.ERR_DISCONNECTED, "BLE device not connected").
    end
    set dev.sim_ble_chars[char_uuid] to payload_hex.
    return.
  end
  Hal.rpc_call(dev, "ble.write", { "uuid": char_uuid, "hex": payload_hex }).
end

function ble_read(dev as HalDevice, char_uuid as Text) as Text
  if char_uuid == "" then
    Core.raise_robotics(Core.ERR_VALIDATION, "BLE characteristic UUID required").
  end
  Hal.require_capability(dev, "ble_gatt").
  if Hal.is_sim(dev) then
    if dev.sim_ble_connected == "" then
      Core.raise_robotics(Core.ERR_DISCONNECTED, "BLE device not connected").
    end
    if Collections.has(dev.sim_ble_chars, char_uuid) then
      return Conversion.expect_text(dev.sim_ble_chars[char_uuid]).
    end
    return "".
  end
  let hex as Text be Conversion.expect_text(Hal.rpc_call(dev, "ble.read", { "uuid": char_uuid })).
  Binary.from_hex(hex).
  return hex.
end

function ble_disconnect(dev as HalDevice) as Void
  Hal.require_capability(dev, "ble_disconnect").
  if Hal.is_sim(dev) then
    set dev.sim_ble_connected to "".
    return.
  end
  Hal.rpc_call(dev, "ble.disconnect", {}).
end
