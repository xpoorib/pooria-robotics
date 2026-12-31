# Unit tests: Core helpers & SafetyGuard limits / E-stop / watchdog / overcurrent.
use Conversion.
use Math.
use "../src/Core.por".
use "../src/Safety.por".

# Core math & conversion helpers.
assert(Core.clamp_num(2.5, 0.0, 1.0) == 1.0, "clamp_num hi").
assert(Core.clamp_num(-2.0, 0.0, 1.0) == 0.0, "clamp_num lo").
assert(Core.clamp_int(99, 0, 10) == 10, "clamp_int hi").
assert(Core.approx_eq(Core.map_range(5.0, 0.0, 10.0, 100.0, 200.0), 150.0, 0.0001), "map_range midpoint").
assert(Core.approx_eq(Core.acos(0.5), Math.PI / 3.0, 0.0001), "acos(0.5) = pi/3").
assert(Core.approx_eq(Core.asin(0.5), Math.PI / 6.0, 0.0001), "asin(0.5) = pi/6").
assert(Core.approx_eq(Core.normalize_angle(3.0 * Math.PI), Math.PI, 0.0001) or Core.approx_eq(Core.normalize_angle(3.0 * Math.PI), 0.0 - Math.PI, 0.0001), "normalize angle").
assert(Core.decode_i16_be(255, 254) == -2, "decode_i16_be negative").
assert(Core.decode_i16_be(64, 0) == 16384, "decode_i16_be +1g").
assert(Core.decode_u16_le(52, 18) == 4660, "decode_u16_le").
assert(Core.bit_and(12, 10) == 8, "bit_and").
assert(Core.bit_or(12, 10) == 14, "bit_or").
assert(Core.safe_device_path("/dev/ttyUSB0"), "safe ttyUSB0").
assert(not Core.safe_device_path("/dev/../etc/passwd"), "reject traversal").
assert(not Core.safe_device_path("/dev/ttyUSB0;rm"), "reject semicolon").
# Validation rejects non-finite / bad pin / bad I2C addr.
let caught_pin as Bool be false.
attempt
  Core.require_pin(99, 27).
rescue e as Error
  set caught_pin to true.
end
assert(caught_pin, "pin out of range must raise").
let caught_addr as Bool be false.
attempt
  Core.require_i2c_addr(200).
rescue e as Error
  set caught_addr to true.
end
assert(caught_addr, "I2C addr > 127 must raise").
# SafetyGuard limits, E-stop latching, hook execution, and explicit reset.
let lim as SafetyLimits be Safety.strict_limits(0.75, 2.0, 200).
let guard as SafetyGuard be Safety.new_guard(lim).
assert(Core.approx_eq(Safety.clamp_motor_speed(guard, 1.0), 0.75, 0.0001), "motor clamp hi").
assert(Core.approx_eq(Safety.clamp_motor_speed(guard, -1.0), -0.75, 0.0001), "motor clamp lo").
assert(Core.approx_eq(Safety.slew_limit(0.0, 1.0, 2.0, 0.1), 0.2, 0.0001), "slew limit").
assert(Core.approx_eq(Safety.clamp_servo_angle(guard, 180.0), 170.0, 0.0001), "servo clamp hi").
let hook_hits as Map[Any, Any] be { "n": 0 }.
let stop_fn as Func be function() as Void
  set hook_hits["n"] to Conversion.expect_int(hook_hits["n"]) + 1.
  end.
Safety.on_estop(guard, stop_fn).
Safety.trigger_estop(guard, "test button").
assert(guard.estop_active, "estop must latch").
assert(Conversion.expect_int(hook_hits["n"]) == 1, "estop hook must run").
assert(Safety.clamp_motor_speed(guard, 0.5) == 0.0, "motor speed zero while estop").
let blocked as Bool be false.
attempt
  Safety.assert_motion_allowed(guard).
rescue e as Error
  set blocked to true.
end
assert(blocked, "motion blocked during estop").
let bad_reset1 as Map[Any, Any] be Safety.reset_estop(guard, false, "ok").
assert(not Core.is_ok(bad_reset1), "reset without confirm must fail").
let bad_reset2 as Map[Any, Any] be Safety.reset_estop(guard, true, "").
assert(not Core.is_ok(bad_reset2), "reset without note must fail").
let good_reset as Map[Any, Any] be Safety.reset_estop(guard, true, "bench clear").
assert(Core.is_ok(good_reset) and not guard.estop_active, "confirmed reset clears estop").
# Watchdog & overcurrent auto E-stop.
let wd_ok as Bool be Safety.check_watchdog(guard, guard.last_heartbeat_ms + 500).
assert(not wd_ok and guard.estop_active, "watchdog timeout must latch estop").
Safety.reset_estop(guard, true, "after wd").
let oc_ok as Bool be Safety.report_current(guard, 9.9).
assert(not oc_ok and guard.estop_active, "overcurrent must latch estop").
assert(Safety.fault_count(guard) >= 3, "fault log recorded events").
print("unit_core_safety_test: PASS").
