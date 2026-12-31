# Safety module: motor limits, slew-rate limiting, watchdog, fault log,
# and latched emergency stop (E-stop).
use Collections.
use Conversion.
use Time.
use "Core.por".

type SafetyLimits { max_motor_speed as Num, max_motor_accel as Num, max_pwm_duty as Num, max_current_a as Num, min_servo_deg as Num, max_servo_deg as Num, max_linear_mps as Num, max_angular_radps as Num, watchdog_ms as Int }

type FaultEvent { timestamp_ms as Int, category as Text, source as Text, message as Text }

type SafetyGuard { limits as SafetyLimits, estop_active as Bool, estop_reason as Text, last_heartbeat_ms as Int, faults as List[Any], stop_hooks as List[Any], current_draw_a as Num }

function default_limits() as SafetyLimits
  return SafetyLimits { max_motor_speed: 0.85, max_motor_accel: 2.0, max_pwm_duty: 0.85, max_current_a: 3.0, min_servo_deg: 5.0, max_servo_deg: 175.0, max_linear_mps: 1.0, max_angular_radps: 2.5, watchdog_ms: 500 }.
end

function strict_limits(max_speed as Num, max_accel as Num, watchdog_ms as Int) as SafetyLimits
  if not Core.is_finite(max_speed) or max_speed <= 0.0 or max_speed > 1.0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "max_speed must be in (0.0, 1.0]").
  end
  if not Core.is_finite(max_accel) or max_accel <= 0.0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "max_accel must be > 0.0").
  end
  if watchdog_ms < 0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "watchdog_ms must be >= 0").
  end
  return SafetyLimits { max_motor_speed: max_speed, max_motor_accel: max_accel, max_pwm_duty: 0.85, max_current_a: 2.5, min_servo_deg: 10.0, max_servo_deg: 170.0, max_linear_mps: 0.6, max_angular_radps: 1.8, watchdog_ms: watchdog_ms }.
end

# Monotonic milliseconds for watchdog/debounce decisions. Wall-clock timestamps
# remain in fault records for diagnostics, but must not drive timeout logic.
function monotonic_ms() as Int
  return Core.monotonic_ms().
end

function new_guard(limits as SafetyLimits) as SafetyGuard
  return SafetyGuard { limits: limits, estop_active: false, estop_reason: "", last_heartbeat_ms: monotonic_ms(), faults: [], stop_hooks: [], current_draw_a: 0.0 }.
end

function record_fault(guard as SafetyGuard, category as Text, source as Text, message as Text) as Void
  let ev be FaultEvent { timestamp_ms: Time.now(), category: category, source: source, message: message }.
  Collections.push(guard.faults, ev).
  if len(guard.faults) > 256 then
    Collections.remove_at(guard.faults, 0).
  end
end

# Register a zero-argument callback invoked whenever E-stop triggers.
function on_estop(guard as SafetyGuard, hook as Func) as Void
  Collections.push(guard.stop_hooks, hook).
end

# Latches emergency stop and runs all registered safe-state hooks.
function trigger_estop(guard as SafetyGuard, reason as Text) as Void
  if not guard.estop_active then
    set guard.estop_active to true.
    set guard.estop_reason to reason.
    record_fault(guard, Core.ERR_ESTOP, "safety", "E-STOP latched: " + reason).
  end
  for h in guard.stop_hooks do
    let fn as Func be Conversion.expect_func(h).
    attempt
      fn().
    rescue e as Error
      record_fault(guard, Core.ERR_HARDWARE, "estop-hook", e.message).
    end
  end
end

# Requires explicit operator confirmation token to clear a latched E-stop.
function reset_estop(guard as SafetyGuard, confirm as Bool, operator_note as Text) as Map[Any, Any]
  if not confirm then
    return Core.err_result(Core.ERR_SAFETY, "E-stop reset requires explicit confirm=true").
  end
  if operator_note == "" then
    return Core.err_result(Core.ERR_SAFETY, "E-stop reset requires non-empty operator note").
  end
  set guard.estop_active to false.
  set guard.estop_reason to "".
  set guard.last_heartbeat_ms to monotonic_ms().
  set guard.current_draw_a to 0.0.
  record_fault(guard, "info", "safety", "E-stop cleared by operator: " + operator_note).
  return Core.ok_result(true).
end

function feed_watchdog(guard as SafetyGuard) as Void
  set guard.last_heartbeat_ms to monotonic_ms().
end

function check_watchdog(guard as SafetyGuard, now_ms as Int) as Bool
  if guard.limits.watchdog_ms <= 0 then
    return true.
  end
  let elapsed as Int be now_ms - guard.last_heartbeat_ms.
  if elapsed < 0 then
    trigger_estop(guard, "watchdog clock moved backwards").
    return false.
  end
  if elapsed > guard.limits.watchdog_ms then
    trigger_estop(guard, "watchdog timeout after " + to_text(elapsed) + "ms").
    return false.
  end
  return true.
end

function check_watchdog_current(guard as SafetyGuard) as Bool
  return check_watchdog(guard, monotonic_ms()).
end

function assert_motion_allowed(guard as SafetyGuard) as Void
  if guard.estop_active then
    Core.raise_robotics(Core.ERR_ESTOP, "motion blocked by E-stop: " + guard.estop_reason).
  end
end

function clamp_motor_speed(guard as SafetyGuard, speed as Num) as Num
  Core.require_finite(speed, "motor speed").
  if guard.estop_active then
    return 0.0.
  end
  let lim as Num be guard.limits.max_motor_speed.
  return Core.clamp_num(speed, 0.0 - lim, lim).
end

function slew_limit(prev as Num, target as Num, max_rate as Num, dt_s as Num) as Num
  Core.require_finite(prev, "prev").
  Core.require_finite(target, "target").
  Core.require_finite(max_rate, "maximum slew rate").
  Core.require_finite(dt_s, "slew dt_s").
  if dt_s <= 0.0 or max_rate <= 0.0 then
    return prev.
  end
  let max_delta as Num be max_rate * dt_s.
  let delta as Num be target - prev.
  if delta > max_delta then
    return prev + max_delta.
  end
  if delta < 0.0 - max_delta then
    return prev - max_delta.
  end
  return target.
end

function clamp_servo_angle(guard as SafetyGuard, angle_deg as Num) as Num
  Core.require_finite(angle_deg, "servo angle").
  return Core.clamp_num(angle_deg, guard.limits.min_servo_deg, guard.limits.max_servo_deg).
end

function report_current(guard as SafetyGuard, amps as Num) as Bool
  Core.require_finite(amps, "current_a").
  if amps < 0.0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "current draw must be >= 0").
  end
  set guard.current_draw_a to amps.
  if amps > guard.limits.max_current_a then
    trigger_estop(guard, "overcurrent " + to_text(amps) + "A > " + to_text(guard.limits.max_current_a) + "A").
    return false.
  end
  return true.
end

function fault_count(guard as SafetyGuard) as Int
  return len(guard.faults).
end

function clear_faults(guard as SafetyGuard) as Void
  while len(guard.faults) > 0 do
    Collections.pop(guard.faults).
  end
end

function status_map(guard as SafetyGuard) as Map[Any, Any]
  return { "estop_active": guard.estop_active, "estop_reason": guard.estop_reason, "max_motor_speed": guard.limits.max_motor_speed, "max_motor_accel": guard.limits.max_motor_accel, "max_pwm_duty": guard.limits.max_pwm_duty, "max_current_a": guard.limits.max_current_a, "current_draw_a": guard.current_draw_a, "watchdog_ms": guard.limits.watchdog_ms, "fault_count": len(guard.faults) }.
end
