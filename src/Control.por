# Control module: PID controller (anti-windup, derivative-on-measurement,
# optional D-term low-pass filter, output clamp, deadband), filters, and
# trapezoidal velocity profiling.
use Math.
use "Core.por".

type PID { kp as Num, ki as Num, kd as Num, out_min as Num, out_max as Num, int_min as Num, int_max as Num, deadband as Num, deriv_alpha as Num, deriv_on_meas as Bool, integral as Num, prev_error as Num, prev_meas as Num, prev_deriv as Num, initialized as Bool, enabled as Bool }

type LowPassFilter { alpha as Num, value as Num, initialized as Bool }

type ComplementaryFilter { alpha as Num, angle as Num, initialized as Bool }

function new_pid(kp as Num, ki as Num, kd as Num, out_min as Num, out_max as Num) as PID
  Core.require_finite(kp, "kp").
  Core.require_finite(ki, "ki").
  Core.require_finite(kd, "kd").
  Core.require_finite(out_min, "PID out_min").
  Core.require_finite(out_max, "PID out_max").
  if out_min >= out_max then
    Core.raise_robotics(Core.ERR_VALIDATION, "PID out_min must be < out_max").
  end
  return PID { kp: Core.require_finite(kp, "kp"), ki: Core.require_finite(ki, "ki"), kd: Core.require_finite(kd, "kd"), out_min: out_min, out_max: out_max, int_min: out_min, int_max: out_max, deadband: 0.0, deriv_alpha: 1.0, deriv_on_meas: true, integral: 0.0, prev_error: 0.0, prev_meas: 0.0, prev_deriv: 0.0, initialized: false, enabled: true }.
end

function set_pid_integral_limits(pid as PID, lo as Num, hi as Num) as Void
  Core.require_finite(lo, "integral lower limit").
  Core.require_finite(hi, "integral upper limit").
  if lo >= hi then
    Core.raise_robotics(Core.ERR_VALIDATION, "integral limits must satisfy lo < hi").
  end
  set pid.int_min to lo.
  set pid.int_max to hi.
  set pid.integral to Core.clamp_num(pid.integral, lo, hi).
end

function set_pid_deadband(pid as PID, deadband as Num) as Void
  Core.require_finite(deadband, "PID deadband").
  if deadband < 0.0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "deadband must be >= 0").
  end
  set pid.deadband to deadband.
end

function set_pid_deriv_filter(pid as PID, alpha as Num) as Void
  Core.require_finite(alpha, "derivative filter alpha").
  set pid.deriv_alpha to Core.clamp_num(alpha, 0.01, 1.0).
end

function set_pid_deriv_on_measurement(pid as PID, enabled as Bool) as Void
  set pid.deriv_on_meas to enabled.
end

function set_pid_gains(pid as PID, kp as Num, ki as Num, kd as Num) as Void
  set pid.kp to Core.require_finite(kp, "kp").
  set pid.ki to Core.require_finite(ki, "ki").
  set pid.kd to Core.require_finite(kd, "kd").
end

function reset_pid(pid as PID) as Void
  set pid.integral to 0.0.
  set pid.prev_error to 0.0.
  set pid.prev_meas to 0.0.
  set pid.prev_deriv to 0.0.
  set pid.initialized to false.
end

function set_pid_enabled(pid as PID, enabled as Bool) as Void
  if not enabled then
    reset_pid(pid).
  end
  set pid.enabled to enabled.
end

# Compute one PID update step with back-calculation anti-windup clamping.
function pid_update(pid as PID, setpoint as Num, measurement as Num, dt_s as Num) as Num
  if not pid.enabled then
    return 0.0.
  end
  Core.require_finite(setpoint, "setpoint").
  Core.require_finite(measurement, "measurement").
  Core.require_finite(dt_s, "PID dt_s").
  if dt_s <= 0.0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "PID dt_s must be > 0").
  end
  let err as Num be setpoint - measurement.
  if Math.abs_num(err) <= pid.deadband then
    set err to 0.0.
  end
  let p_term as Num be pid.kp * err.
  let raw_deriv as Num be 0.0.
  if pid.initialized then
    if pid.deriv_on_meas then
      set raw_deriv to 0.0 - (measurement - pid.prev_meas) / dt_s.
    else
      set raw_deriv to (err - pid.prev_error) / dt_s.
    end
  end
  let filt_deriv as Num be pid.deriv_alpha * raw_deriv + (1.0 - pid.deriv_alpha) * pid.prev_deriv.
  let d_term as Num be pid.kd * filt_deriv.
  # Conditional integration (anti-windup): only integrate if not saturating in same direction.
  let cand_i as Num be Core.clamp_num(pid.integral + err * dt_s, pid.int_min, pid.int_max).
  let unsat as Num be p_term + pid.ki * cand_i + d_term.
  let sat_high as Bool be unsat > pid.out_max and err > 0.0.
  let sat_low as Bool be unsat < pid.out_min and err < 0.0.
  if not sat_high and not sat_low then
    set pid.integral to cand_i.
  end
  let out as Num be Core.clamp_num(p_term + pid.ki * pid.integral + d_term, pid.out_min, pid.out_max).
  set pid.prev_error to err.
  set pid.prev_meas to measurement.
  set pid.prev_deriv to filt_deriv.
  set pid.initialized to true.
  return out.
end

function new_low_pass(alpha as Num) as LowPassFilter
  Core.require_finite(alpha, "low-pass alpha").
  return LowPassFilter { alpha: Core.clamp_num(alpha, 0.01, 1.0), value: 0.0, initialized: false }.
end

function low_pass_update(flt as LowPassFilter, sample as Num) as Num
  Core.require_finite(sample, "sample").
  if not flt.initialized then
    set flt.value to sample.
    set flt.initialized to true.
    return sample.
  end
  set flt.value to flt.alpha * sample + (1.0 - flt.alpha) * flt.value.
  return flt.value.
end

function new_complementary(alpha as Num) as ComplementaryFilter
  Core.require_finite(alpha, "complementary alpha").
  return ComplementaryFilter { alpha: Core.clamp_num(alpha, 0.0, 1.0), angle: 0.0, initialized: false }.
end

# Fuses gyroscope rate (deg/s) with accelerometer tilt estimate (deg).
function complementary_update(flt as ComplementaryFilter, accel_deg as Num, gyro_dps as Num, dt_s as Num) as Num
  Core.require_finite(accel_deg, "accelerometer angle").
  Core.require_finite(gyro_dps, "gyroscope rate").
  Core.require_finite(dt_s, "complementary dt_s").
  if dt_s <= 0.0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "complementary dt_s must be > 0").
  end
  if not flt.initialized then
    set flt.angle to accel_deg.
    set flt.initialized to true.
    return accel_deg.
  end
  let predicted as Num be flt.angle + gyro_dps * dt_s.
  set flt.angle to flt.alpha * predicted + (1.0 - flt.alpha) * accel_deg.
  return flt.angle.
end

# Computes bounded step velocity approaching a target speed with max accel.
function ramp_velocity(current_v as Num, target_v as Num, max_accel as Num, dt_s as Num) as Num
  Core.require_finite(current_v, "current velocity").
  Core.require_finite(target_v, "target velocity").
  Core.require_finite(max_accel, "maximum acceleration").
  Core.require_finite(dt_s, "ramp dt_s").
  if dt_s <= 0.0 or max_accel <= 0.0 then
    return current_v.
  end
  let max_dv as Num be max_accel * dt_s.
  let dv as Num be target_v - current_v.
  if dv > max_dv then
    return current_v + max_dv.
  end
  if dv < 0.0 - max_dv then
    return current_v - max_dv.
  end
  return target_v.
end
