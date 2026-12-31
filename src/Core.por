# Core utilities: error helpers, validation, clamping, bit ops, and units.
use Conversion.
use Math.
use Strings.
use Time.

fix SDK_NAME be "pooria-robotics".
fix SDK_VERSION be "0.1.0".
fix PROTOCOL_VERSION be 1.
# Standard robotics error categories.
fix ERR_VALIDATION be "validation".
fix ERR_SAFETY be "safety".
fix ERR_ESTOP be "estop".
fix ERR_HARDWARE be "hardware".
fix ERR_BUS be "bus".
fix ERR_TIMEOUT be "timeout".
fix ERR_DISCONNECTED be "disconnected".
fix ERR_PROTOCOL be "protocol".
fix ERR_UNSUPPORTED be "unsupported".
fix ERR_OVERCURRENT be "overcurrent".
fix ERR_LIMIT be "limit".
fix ERR_CONFIG be "configuration".

function ok_result(data as Any) as Map[Any, Any]
  return { "ok": true, "category": "", "message": "", "data": data }.
end

function err_result(category as Text, message as Text) as Map[Any, Any]
  return { "ok": false, "category": category, "message": message, "data": nil }.
end

function is_ok(res as Map[Any, Any]) as Bool
  attempt
    return Conversion.expect_bool(res["ok"]).
  rescue e as Error
    return false.
  end
  return false.
end

function unwrap(res as Map[Any, Any]) as Any
  if not is_ok(res) then
    let cat as Text be "hardware".
    let msg as Text be "operation failed".
    attempt
      set cat to Conversion.expect_text(res["category"]).
      set msg to Conversion.expect_text(res["message"]).
    rescue e as Error
      set msg to "operation failed".
    end
    raise "[" + cat + "] " + msg.
  end
  return res["data"].
end

function raise_robotics(category as Text, message as Text) as Void
  raise "[" + category + "] " + message.
end

# Monotonic milliseconds for debounce, watchdog and staleness decisions.
# Time.now() is wall time and is reserved for diagnostic timestamps.
function monotonic_ms() as Int
  return Math.round(Time.clock() * 1000.0).
end

function clamp_num(v as Num, lo as Num, hi as Num) as Num
  require_finite(v, "clamp value").
  require_finite(lo, "clamp lower bound").
  require_finite(hi, "clamp upper bound").
  if lo > hi then
    raise_robotics(ERR_VALIDATION, "clamp lower bound exceeds upper bound").
  end
  if v < lo then
    return lo.
  end
  if v > hi then
    return hi.
  end
  return v.
end

function clamp_int(v as Int, lo as Int, hi as Int) as Int
  if lo > hi then
    raise_robotics(ERR_VALIDATION, "integer clamp lower bound exceeds upper bound").
  end
  if v < lo then
    return lo.
  end
  if v > hi then
    return hi.
  end
  return v.
end

function map_range(v as Num, in_min as Num, in_max as Num, out_min as Num, out_max as Num) as Num
  require_finite(v, "map_range value").
  require_finite(in_min, "map_range input minimum").
  require_finite(in_max, "map_range input maximum").
  require_finite(out_min, "map_range output minimum").
  require_finite(out_max, "map_range output maximum").
  let span as Num be in_max - in_min.
  if Math.abs_num(span) < 1e-12 then
    raise_robotics(ERR_VALIDATION, "map_range input span must be non-zero").
  end
  return out_min + (v - in_min) / span * (out_max - out_min).
end

function is_finite(v as Num) as Bool
  # NaN fails self-equality; infinities equal +/- large bounds checks.
  if v != v then
    return false.
  end
  if v > 1e+300 or v < -1e+300 then
    return false.
  end
  return true.
end

function require_finite(v as Num, name as Text) as Num
  if not is_finite(v) then
    raise_robotics(ERR_VALIDATION, name + " must be a finite number").
  end
  return v.
end

function require_pin(pin as Int, max_pin as Int) as Int
  if pin < 0 or pin > max_pin then
    raise_robotics(ERR_VALIDATION, "pin " + to_text(pin) + " out of range 0.." + to_text(max_pin)).
  end
  return pin.
end

function require_i2c_addr(addr as Int) as Int
  if addr < 0 or addr > 127 then
    raise_robotics(ERR_VALIDATION, "I2C address " + to_text(addr) + " out of 7-bit range 0..127").
  end
  return addr.
end

function require_byte(b as Int) as Int
  if b < 0 or b > 255 then
    raise_robotics(ERR_VALIDATION, "byte value " + to_text(b) + " out of range 0..255").
  end
  return b.
end

function i_to_n(v as Int) as Num
  return v.
end

function deg_to_rad(deg as Num) as Num
  return deg * Math.PI / 180.0.
end

function rad_to_deg(rad as Num) as Num
  return rad * 180.0 / Math.PI.
end

function normalize_angle(rad as Num) as Num
  require_finite(rad, "angle").
  let a as Num be rad.
  let two_pi as Num be 2.0 * Math.PI.
  while a > Math.PI do
    set a to a - two_pi.
  end
  while a < 0.0 - Math.PI do
    set a to a + two_pi.
  end
  return a.
end

# Inverse cosine implemented via atan2 because stock Math lacks acos.
function acos(x as Num) as Num
  let c as Num be clamp_num(x, -1.0, 1.0).
  let s as Num be Math.sqrt(Math.max_num(0.0, 1.0 - c * c)).
  return Math.atan2(s, c).
end

# Inverse sine implemented via atan2 because stock Math lacks asin.
function asin(x as Num) as Num
  let c as Num be clamp_num(x, -1.0, 1.0).
  let r as Num be Math.sqrt(Math.max_num(0.0, 1.0 - c * c)).
  return Math.atan2(c, r).
end

function approx_eq(a as Num, b as Num, eps as Num) as Bool
  return Math.abs_num(a - b) <= eps.
end

# Integer bitwise helpers (0..65535 safe) for sensor registers and framing.
function bit_and(a as Int, b as Int) as Int
  let x as Int be a.
  let y as Int be b.
  let out as Int be 0.
  let weight as Int be 1.
  let i as Int be 0.
  while i < 32 do
    if x % 2 != 0 and y % 2 != 0 then
      set out to out + weight.
    end
    set x to x / 2.
    set y to y / 2.
    set weight to weight * 2.
    set i to i + 1.
  end
  return out.
end

function bit_or(a as Int, b as Int) as Int
  let x as Int be a.
  let y as Int be b.
  let out as Int be 0.
  let weight as Int be 1.
  let i as Int be 0.
  while i < 32 do
    if x % 2 != 0 or y % 2 != 0 then
      set out to out + weight.
    end
    set x to x / 2.
    set y to y / 2.
    set weight to weight * 2.
    set i to i + 1.
  end
  return out.
end

function shift_left(v as Int, n as Int) as Int
  if n < 0 or n > 30 then
    raise_robotics(ERR_VALIDATION, "shift count must be 0..30").
  end
  let out as Int be v.
  for i from 1 to n do
    set out to out * 2.
  end
  return out.
end

function shift_right(v as Int, n as Int) as Int
  if n < 0 or n > 30 then
    raise_robotics(ERR_VALIDATION, "shift count must be 0..30").
  end
  let out as Int be v.
  for i from 1 to n do
    set out to out / 2.
  end
  return out.
end

# Signed 16-bit two's-complement helper for big-endian sensor registers.
function decode_i16_be(msb as Int, lsb as Int) as Int
  let raw as Int be require_byte(msb) * 256 + require_byte(lsb).
  if raw >= 32768 then
    return raw - 65536.
  end
  return raw.
end

function decode_u16_be(msb as Int, lsb as Int) as Int
  return require_byte(msb) * 256 + require_byte(lsb).
end

function decode_u16_le(lsb as Int, msb as Int) as Int
  return require_byte(msb) * 256 + require_byte(lsb).
end

function decode_i16_le(lsb as Int, msb as Int) as Int
  let raw as Int be decode_u16_le(lsb, msb).
  if raw >= 32768 then
    return raw - 65536.
  end
  return raw.
end

# Matches the native bridge's deliberately small device-path alphabet. This
# is not a shell-escaping mechanism; it prevents malformed RPC paths and
# traversal before a path reaches an OS device open.
function path_char_allowed(ch as Text) as Bool
  if ch == "/" or ch == "-" or ch == "_" or ch == "." then
    return true.
  end
  let allowed as Text be "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789".
  return Strings.contains(allowed, ch).
end

function safe_device_path(path as Text) as Bool
  if Strings.length(path) == 0 or Strings.length(path) > 128 then
    return false.
  end
  if not Strings.starts_with(path, "/") then
    return false.
  end
  if Strings.contains(path, "..") then
    return false.
  end
  for i from 0 to Strings.length(path) - 1 do
    if not path_char_allowed(Strings.slice(path, i, i + 1)) then
      return false.
    end
  end
  return true.
end
