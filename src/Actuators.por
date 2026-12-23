# Actuators module: Servo, H-bridge DC Motor, and Stepper Motor with
# built-in safety clamping, slew-rate limiting, deadband, and E-stop hooks.
use Math.
use "Core".
use "Gpio".
use "Hal".
use "Pwm".
use "Safety".

type Servo { pwm as PwmChannel, guard as SafetyGuard, min_deg as Num, max_deg as Num, min_pulse_us as Num, max_pulse_us as Num, angle_deg as Num, max_deg_per_s as Num }

type DcMotor { name as Text, dev as HalDevice, guard as SafetyGuard, pwm as PwmChannel, dir_pin_a as Int, dir_pin_b as Int, inverted as Bool, deadband as Num, speed as Num, braked as Bool }

type Stepper { name as Text, dev as HalDevice, guard as SafetyGuard, step_pin as Int, dir_pin as Int, enable_pin as Int, steps_per_rev as Int, microsteps as Int, max_steps_per_s as Num, position_steps as Int, enabled as Bool }

function new_servo(dev as HalDevice, pin as Int, guard as SafetyGuard, min_deg as Num, max_deg as Num, min_pulse_us as Num, max_pulse_us as Num) as Servo
  if min_deg >= max_deg or min_pulse_us >= max_pulse_us then
    Core.raise_robotics(Core.ERR_VALIDATION, "invalid servo calibration range").
  end
  let ch as PwmChannel be Pwm.open(dev, pin, 50, 1.0).
  let s be Servo { pwm: ch, guard: guard, min_deg: Math.max_num(min_deg, guard.limits.min_servo_deg), max_deg: Math.min_num(max_deg, guard.limits.max_servo_deg), min_pulse_us: min_pulse_us, max_pulse_us: max_pulse_us, angle_deg: 90.0, max_deg_per_s: 360.0 }.
  let stop_cb as Func be function() as Void
    Pwm.stop(s.pwm).
    end.
  Safety.on_estop(guard, stop_cb).
  return s.
end

function servo_write(s as Servo, target_deg as Num) as Num
  Safety.assert_motion_allowed(s.guard).
  Core.require_finite(target_deg, "servo target_deg").
  let clamped as Num be Core.clamp_num(target_deg, s.min_deg, s.max_deg).
  set clamped to Safety.clamp_servo_angle(s.guard, clamped).
  let pulse_us as Num be Core.map_range(clamped, s.min_deg, s.max_deg, s.min_pulse_us, s.max_pulse_us).
  Pwm.set_pulse_us(s.pwm, pulse_us).
  set s.angle_deg to clamped.
  return clamped.
end

function servo_write_slewed(s as Servo, target_deg as Num, dt_s as Num) as Num
  Safety.assert_motion_allowed(s.guard).
  let next as Num be Safety.slew_limit(s.angle_deg, target_deg, s.max_deg_per_s, dt_s).
  return servo_write(s, next).
end

function servo_detach(s as Servo) as Void
  Pwm.stop(s.pwm).
end

# H-bridge DC Motor (e.g., L298N / TB6612FNG / DRV8833).
function motor_coast(m as DcMotor) as Void
  Gpio.digital_write(m.dev, m.dir_pin_a, false).
  Gpio.digital_write(m.dev, m.dir_pin_b, false).
  Pwm.stop(m.pwm).
  set m.speed to 0.0.
  set m.braked to false.
end

function new_dc_motor(name as Text, dev as HalDevice, guard as SafetyGuard, pwm_pin as Int, dir_pin_a as Int, dir_pin_b as Int, inverted as Bool, pwm_hz as Int) as DcMotor
  Gpio.set_mode(dev, dir_pin_a, Gpio.MODE_OUTPUT).
  Gpio.set_mode(dev, dir_pin_b, Gpio.MODE_OUTPUT).
  let ch as PwmChannel be Pwm.open(dev, pwm_pin, pwm_hz, guard.limits.max_motor_speed).
  let m be DcMotor { name: name, dev: dev, guard: guard, pwm: ch, dir_pin_a: dir_pin_a, dir_pin_b: dir_pin_b, inverted: inverted, deadband: 0.03, speed: 0.0, braked: false }.
  motor_coast(m).
  let stop_cb as Func be function() as Void
    motor_coast(m).
    end.
  Safety.on_estop(guard, stop_cb).
  return m.
end

function motor_brake(m as DcMotor) as Void
  Gpio.digital_write(m.dev, m.dir_pin_a, true).
  Gpio.digital_write(m.dev, m.dir_pin_b, true).
  Pwm.stop(m.pwm).
  set m.speed to 0.0.
  set m.braked to true.
end

function motor_set_speed(m as DcMotor, command as Num) as Num
  Safety.assert_motion_allowed(m.guard).
  let limited as Num be Safety.clamp_motor_speed(m.guard, command).
  if Math.abs_num(limited) < m.deadband then
    motor_coast(m).
    return 0.0.
  end
  let effective as Num be limited.
  if m.inverted then
    set effective to 0.0 - effective.
  end
  if effective > 0.0 then
    Gpio.digital_write(m.dev, m.dir_pin_a, true).
    Gpio.digital_write(m.dev, m.dir_pin_b, false).
  else
    Gpio.digital_write(m.dev, m.dir_pin_a, false).
    Gpio.digital_write(m.dev, m.dir_pin_b, true).
  end
  let duty as Num be Pwm.set_duty(m.pwm, Math.abs_num(effective)).
  set m.braked to false.
  if effective < 0.0 then
    set m.speed to 0.0 - duty.
  else
    set m.speed to duty.
  end
  if m.inverted then
    set m.speed to 0.0 - m.speed.
  end
  return m.speed.
end

function motor_set_speed_slewed(m as DcMotor, target as Num, dt_s as Num) as Num
  Safety.assert_motion_allowed(m.guard).
  let next as Num be Safety.slew_limit(m.speed, target, m.guard.limits.max_motor_accel, dt_s).
  return motor_set_speed(m, next).
end

# Step/dir stepper motor (e.g., A4988 / DRV8825 / TMC2209).
function stepper_disable(st as Stepper) as Void
  Gpio.digital_write(st.dev, st.enable_pin, true).
  set st.enabled to false.
end

function new_stepper(name as Text, dev as HalDevice, guard as SafetyGuard, step_pin as Int, dir_pin as Int, enable_pin as Int, steps_per_rev as Int, microsteps as Int) as Stepper
  if steps_per_rev <= 0 or microsteps <= 0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "steps_per_rev and microsteps must be > 0").
  end
  Gpio.set_mode(dev, step_pin, Gpio.MODE_OUTPUT).
  Gpio.set_mode(dev, dir_pin, Gpio.MODE_OUTPUT).
  Gpio.set_mode(dev, enable_pin, Gpio.MODE_OUTPUT).
  # Active-low enable on standard stepstick drivers.
  Gpio.digital_write(dev, enable_pin, false).
  let st be Stepper { name: name, dev: dev, guard: guard, step_pin: step_pin, dir_pin: dir_pin, enable_pin: enable_pin, steps_per_rev: steps_per_rev, microsteps: microsteps, max_steps_per_s: 2000.0, position_steps: 0, enabled: true }.
  let stop_cb as Func be function() as Void
    stepper_disable(st).
    end.
  Safety.on_estop(guard, stop_cb).
  return st.
end

function stepper_enable(st as Stepper) as Void
  Safety.assert_motion_allowed(st.guard).
  Gpio.digital_write(st.dev, st.enable_pin, false).
  set st.enabled to true.
end

function stepper_move_steps(st as Stepper, delta_steps as Int, speed_sps as Num) as Int
  Safety.assert_motion_allowed(st.guard).
  if not st.enabled then
    Core.raise_robotics(Core.ERR_SAFETY, "stepper " + st.name + " is disabled").
  end
  if speed_sps <= 0.0 or speed_sps > st.max_steps_per_s then
    Core.raise_robotics(Core.ERR_LIMIT, "stepper speed out of bounds (0, " + to_text(st.max_steps_per_s) + "]").
  end
  if delta_steps == 0 then
    return st.position_steps.
  end
  let fwd as Bool be delta_steps > 0.
  let count as Int be delta_steps.
  if not fwd then
    set count to 0 - delta_steps.
  end
  Gpio.digital_write(st.dev, st.dir_pin, fwd).
  if Hal.is_sim(st.dev) then
    for i from 1 to count do
      Gpio.digital_write(st.dev, st.step_pin, true).
      Gpio.digital_write(st.dev, st.step_pin, false).
    end
  else
    Hal.rpc_call(st.dev, "stepper.move", { "step_pin": st.step_pin, "dir_pin": st.dir_pin, "steps": delta_steps, "speed_sps": speed_sps }).
  end
  set st.position_steps to st.position_steps + delta_steps.
  return st.position_steps.
end

function stepper_angle_deg(st as Stepper) as Num
  let full as Num be Core.i_to_n(st.steps_per_rev * st.microsteps).
  return Core.i_to_n(st.position_steps) * 360.0 / full.
end
