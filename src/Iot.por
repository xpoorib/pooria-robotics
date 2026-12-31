# IoT device management: registry, capability metadata, heartbeat/stale detection,
# desired/reported device shadow, telemetry ring buffer, and safe command dispatch.
use Binary.
use Collections.
use Conversion.
use JSON.
use Time.
use "Core.por".

# Registry timestamps are monotonic milliseconds. Wall-clock time is retained
# only as diagnostic metadata and is never used for stale/online decisions.
type DeviceRegistry { devices as Map[Any, Any] }

function new_registry() as DeviceRegistry
  return DeviceRegistry { devices: {} }.
end

function require_monotonic_ms(now_ms as Int) as Int
  if now_ms < 0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "monotonic timestamp must be >= 0").
  end
  return now_ms.
end

function touch_device(dev as Map[Any, Any], now_ms as Int) as Void
  require_monotonic_ms(now_ms).
  let previous as Int be Conversion.expect_int(dev["last_seen_ms"]).
  if now_ms < previous then
    Core.raise_robotics(Core.ERR_VALIDATION, "monotonic device timestamp moved backwards").
  end
  set dev["last_seen_ms"] to now_ms.
  set dev["last_seen_wall_ms"] to Time.now().
end

function register(reg as DeviceRegistry, device_id as Text, name as Text, board_id as Text, firmware_version as Text, capabilities as List[Any], stale_after_ms as Int) as Map[Any, Any]
  if device_id == "" then
    Core.raise_robotics(Core.ERR_VALIDATION, "device_id must not be empty").
  end
  if stale_after_ms < 100 then
    Core.raise_robotics(Core.ERR_VALIDATION, "stale_after_ms must be >= 100").
  end
  let dev as Map[Any, Any] be { "device_id": device_id, "name": name, "board_id": board_id, "firmware_version": firmware_version, "capabilities": capabilities, "last_seen_ms": Core.monotonic_ms(), "last_seen_wall_ms": Time.now(), "stale_after_ms": stale_after_ms, "desired_state": {}, "reported_state": {}, "telemetry": [], "max_telemetry": 128 }.
  set reg.devices[device_id] to dev.
  return dev.
end

function get_device(reg as DeviceRegistry, device_id as Text) as Map[Any, Any]
  if not Collections.has(reg.devices, device_id) then
    return Core.err_result(Core.ERR_HARDWARE, "unknown device: " + device_id).
  end
  return Core.ok_result(reg.devices[device_id]).
end

function remove_device(reg as DeviceRegistry, device_id as Text) as Bool
  return Collections.remove(reg.devices, device_id).
end

function list_ids(reg as DeviceRegistry) as List[Any]
  let keys as List[Any] be Collections.keys(reg.devices).
  Collections.sort(keys).
  return keys.
end

function heartbeat(dev as Map[Any, Any], now_ms as Int) as Void
  touch_device(dev, now_ms).
end

function is_online(dev as Map[Any, Any], now_ms as Int) as Bool
  require_monotonic_ms(now_ms).
  let last_seen as Int be Conversion.expect_int(dev["last_seen_ms"]).
  let stale_after as Int be Conversion.expect_int(dev["stale_after_ms"]).
  if now_ms < last_seen then
    return false.
  end
  return now_ms - last_seen <= stale_after.
end

function set_desired(dev as Map[Any, Any], key as Text, value as Any) as Void
  let desired as Map[Any, Any] be Conversion.expect_map(dev["desired_state"]).
  set desired[key] to value.
end

function report_state(dev as Map[Any, Any], key as Text, value as Any, now_ms as Int) as Void
  touch_device(dev, now_ms).
  let reported as Map[Any, Any] be Conversion.expect_map(dev["reported_state"]).
  set reported[key] to value.
end

function shadow_delta(dev as Map[Any, Any]) as Map[Any, Any]
  let desired as Map[Any, Any] be Conversion.expect_map(dev["desired_state"]).
  let reported as Map[Any, Any] be Conversion.expect_map(dev["reported_state"]).
  let delta as Map[Any, Any] be {}.
  let keys as List[Any] be Collections.keys(desired).
  for k in keys do
    if not Collections.has(reported, k) or not Collections.eq(reported[k], desired[k]) then
      set delta[k] to desired[k].
    end
  end
  return delta.
end

function record_telemetry(dev as Map[Any, Any], metric as Text, value as Any, now_ms as Int) as Void
  touch_device(dev, now_ms).
  let tel as List[Any] be Conversion.expect_list(dev["telemetry"]).
  let max_tel as Int be Conversion.expect_int(dev["max_telemetry"]).
  Collections.push(tel, { "ts_ms": now_ms, "metric": metric, "value": value }).
  if len(tel) > max_tel then
    Collections.remove_at(tel, 0).
  end
end

function validate_command(dev as Map[Any, Any], command as Map[Any, Any], estop_active as Bool) as Map[Any, Any]
  if not Collections.has(command, "action") then
    return Core.err_result(Core.ERR_VALIDATION, "command missing action field").
  end
  let action as Text be Conversion.expect_text(command["action"]).
  if action == "estop" or action == "stop" or action == "ping" then
    return Core.ok_result(true).
  end
  if estop_active then
    return Core.err_result(Core.ERR_ESTOP, "command blocked while E-stop is latched: " + action).
  end
  let caps as List[Any] be Conversion.expect_list(dev["capabilities"]).
  if not Collections.contains(caps, action) then
    return Core.err_result(Core.ERR_UNSUPPORTED, "device " + Conversion.expect_text(dev["device_id"]) + " does not advertise capability: " + action).
  end
  return Core.ok_result(true).
end

# Validate OTA manifest structure only. This does not verify a cryptographic
# signature or flash firmware; no OTA verifier/installer is implemented.
function validate_ota_manifest(manifest as Map[Any, Any]) as Map[Any, Any]
  let required as List[Any] be ["board_id", "version", "sha256", "signature", "size_bytes"].
  for k in required do
    if not Collections.has(manifest, k) then
      return Core.err_result(Core.ERR_VALIDATION, "OTA manifest missing field: " + to_text(k)).
    end
  end
  let sha as Text be Conversion.expect_text(manifest["sha256"]).
  let sig as Text be Conversion.expect_text(manifest["signature"]).
  let size_b as Int be Conversion.expect_int(manifest["size_bytes"]).
  let sha_valid as Bool be true.
  attempt
    let sha_bytes as List[Any] be Binary.from_hex(sha).
    if len(sha_bytes) != 32 then
      set sha_valid to false.
    end
  rescue e as Error
    set sha_valid to false.
  end
  if not sha_valid then
    return Core.err_result(Core.ERR_VALIDATION, "OTA sha256 must be 64 hex chars").
  end
  if sig == "" then
    return Core.err_result(Core.ERR_SAFETY, "empty OTA signature field rejected").
  end
  if size_b <= 0 or size_b > 16777216 then
    return Core.err_result(Core.ERR_LIMIT, "OTA firmware size out of bounds").
  end
  return Core.ok_result({ "fields_validated": true, "signature_verified": false, "verification_status": "not-implemented", "board_id": manifest["board_id"], "version": manifest["version"] }).
end

function device_snapshot(dev as Map[Any, Any], now_ms as Int) as Map[Any, Any]
  let tel as List[Any] be Conversion.expect_list(dev["telemetry"]).
  return { "device_id": dev["device_id"], "name": dev["name"], "board_id": dev["board_id"], "firmware_version": dev["firmware_version"], "online": is_online(dev, now_ms), "last_seen_ms": dev["last_seen_ms"], "capabilities": dev["capabilities"], "desired": dev["desired_state"], "reported": dev["reported_state"], "delta": shadow_delta(dev), "telemetry_count": len(tel) }.
end

function export_registry_json(reg as DeviceRegistry, now_ms as Int) as Text
  let out as Map[Any, Any] be {}.
  let keys as List[Any] be list_ids(reg).
  for k in keys do
    let d as Map[Any, Any] be Conversion.expect_map(reg.devices[k]).
    set out[Conversion.expect_text(k)] to device_snapshot(d, now_ms).
  end
  return JSON.stringify_pretty(out).
end
