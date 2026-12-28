# Communications module: Wi-Fi and Bluetooth/BLE management over HAL.
# On real Linux hosts, pooria-hw-bridge probes /sys/class/net, nmcli,
# /sys/class/bluetooth, and bluetoothctl (argv-only, no shell).
use Collections.
use Conversion.
use Strings.
use "Core".
use "Hal".

# --- Wi-Fi --------------------------------------------------------------
function wifi_scan(dev as HalDevice) as List[Any]
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "wifi:scan").
    return dev.sim_wifi_aps.
  end
  return Conversion.expect_list(Hal.rpc_call(dev, "wifi.scan", {})).
end

function wifi_status(dev as HalDevice) as Map[Any, Any]
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "wifi:status").
    return { "supported": dev.profile.has_wifi, "connected": dev.sim_wifi_connected != "", "ssid": dev.sim_wifi_connected, "backend": "sim" }.
  end
  return Conversion.expect_map(Hal.rpc_call(dev, "wifi.status", {})).
end

function wifi_connect(dev as HalDevice, ssid as Text, psk as Text) as Map[Any, Any]
  if ssid == "" or Strings.length(ssid) > 32 then
    return Core.err_result(Core.ERR_VALIDATION, "Wi-Fi SSID length must be 1..32").
  end
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "wifi:connect").
    for ap in dev.sim_wifi_aps do
      let m as Map[Any, Any] be Conversion.expect_map(ap).
      if Conversion.expect_text(m["ssid"]) == ssid then
        set dev.sim_wifi_connected to ssid.
        return Core.ok_result({ "connected": true, "ssid": ssid }).
      end
    end
    return Core.err_result(Core.ERR_HARDWARE, "SSID not found in simulated scan: " + ssid).
  end
  let res as Any be Hal.rpc_call(dev, "wifi.connect", { "ssid": ssid, "psk": psk }).
  return Core.ok_result(res).
end

function wifi_disconnect(dev as HalDevice) as Void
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
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "ble:connect").
    for d in dev.sim_ble_devs do
      let m as Map[Any, Any] be Conversion.expect_map(d).
      if Conversion.expect_text(m["address"]) == address then
        set dev.sim_ble_connected to address.
        return Core.ok_result({ "connected": true, "address": address }).
      end
    end
    return Core.err_result(Core.ERR_HARDWARE, "BLE device not found: " + address).
  end
  return Core.ok_result(Hal.rpc_call(dev, "ble.connect", { "address": address })).
end

function ble_write(dev as HalDevice, char_uuid as Text, payload_hex as Text) as Void
  if char_uuid == "" then
    Core.raise_robotics(Core.ERR_VALIDATION, "BLE characteristic UUID required").
  end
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
  if Hal.is_sim(dev) then
    if dev.sim_ble_connected == "" then
      Core.raise_robotics(Core.ERR_DISCONNECTED, "BLE device not connected").
    end
    if Collections.has(dev.sim_ble_chars, char_uuid) then
      return Conversion.expect_text(dev.sim_ble_chars[char_uuid]).
    end
    return "".
  end
  return Conversion.expect_text(Hal.rpc_call(dev, "ble.read", { "uuid": char_uuid })).
end

function ble_disconnect(dev as HalDevice) as Void
  if Hal.is_sim(dev) then
    set dev.sim_ble_connected to "".
    return.
  end
  Hal.rpc_call(dev, "ble.disconnect", {}).
end
