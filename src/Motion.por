# Robot movement abstractions for differential-drive mobile robots.
# Angular fields ending in radps are radians/second. Pose updates from real
# hardware require measured wheel-angle deltas; simulated pose is opt-in/modelled.
use Math.
use "Actuators.por".
use "Control.por".
use "Core.por".
use "Hal.por".
use "Kinematics.por".
use "Safety.por".

type MobileRobot { name as Text, kin as DiffDriveConfig, guard as SafetyGuard, left_motor as DcMotor, right_motor as DcMotor, pose as Pose2D, twist as Twist2D, heading_pid as PID, linear_pid as PID, encoder_feedback as Bool, simulated_pose as Bool }

function new_mobile_robot(name as Text, kin as DiffDriveConfig, guard as SafetyGuard, left_motor as DcMotor, right_motor as DcMotor) as MobileRobot
  let hp as PID be Control.new_pid(2.2, 0.0, 0.15, 0.0 - guard.limits.max_angular_radps, guard.limits.max_angular_radps).
  let lp as PID be Control.new_pid(1.2, 0.0, 0.05, 0.0, guard.limits.max_linear_mps).
  # The in-memory backend can provide an explicitly simulated encoder model.
  # A real/mixed backend starts with no pose feedback and fails closed.
  let simulated as Bool be Hal.is_sim(left_motor.dev) and Hal.is_sim(right_motor.dev).
  return MobileRobot { name: name, kin: kin, guard: guard, left_motor: left_motor, right_motor: right_motor, pose: Pose2D { x: 0.0, y: 0.0, theta: 0.0 }, twist: Twist2D { linear_mps: 0.0, angular_radps: 0.0 }, heading_pid: hp, linear_pid: lp, encoder_feedback: simulated, simulated_pose: simulated }.
end

# Select measured encoder feedback or the explicitly simulated model. Measured
# mode does not infer encoder values from motor duty or commanded wheel speeds.
function set_encoder_feedback(bot as MobileRobot, enabled as Bool, simulated as Bool) as Void
  if enabled and simulated and (not Hal.is_sim(bot.left_motor.dev) or not Hal.is_sim(bot.right_motor.dev)) then
    Core.raise_robotics(Core.ERR_CONFIG, "simulated pose requires two simulated drive motors").
  end
  set bot.encoder_feedback to enabled.
  set bot.simulated_pose to enabled and simulated.
end

# Apply measured wheel-angle deltas (radians) to pose. Call this from an
# encoder sampling loop; no motor command is consulted here.
function update_pose_from_encoders(bot as MobileRobot, left_delta_rad as Num, right_delta_rad as Num) as Pose2D
  set bot.encoder_feedback to true.
  set bot.simulated_pose to false.
  set bot.pose to Kinematics.integrate_pose_from_wheel_deltas(bot.pose, bot.kin, left_delta_rad, right_delta_rad).
  return bot.pose.
end

# Deterministic simulation-only encoder model. This is not physical odometry;
# it exists so the world/nav demos can exercise the same delta-based integrator.
function simulate_pose_step(bot as MobileRobot, dt_s as Num) as Pose2D
  if not bot.simulated_pose or not Hal.is_sim(bot.left_motor.dev) or not Hal.is_sim(bot.right_motor.dev) then
    Core.raise_robotics(Core.ERR_UNSUPPORTED, "simulate_pose_step requires the explicit simulated pose model").
  end
  let dt as Num be Core.require_finite(dt_s, "dt_s").
  if dt < 0.0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "dt_s must be >= 0").
  end
  let v as Num be bot.twist.linear_mps.
  let w as Num be bot.twist.angular_radps.
  let left_delta as Num be (v - w * bot.kin.wheel_base_m * 0.5) / bot.kin.wheel_radius_m * dt.
  let right_delta as Num be (v + w * bot.kin.wheel_base_m * 0.5) / bot.kin.wheel_radius_m * dt.
  set bot.pose to Kinematics.integrate_pose_from_wheel_deltas(bot.pose, bot.kin, left_delta, right_delta).
  return bot.pose.
end

function stop(bot as MobileRobot) as Void
  Actuators.motor_coast(bot.left_motor).
  Actuators.motor_coast(bot.right_motor).
  set bot.twist to Twist2D { linear_mps: 0.0, angular_radps: 0.0 }.
end

function brake(bot as MobileRobot) as Void
  Actuators.motor_brake(bot.left_motor).
  Actuators.motor_brake(bot.right_motor).
  set bot.twist to Twist2D { linear_mps: 0.0, angular_radps: 0.0 }.
end

function drive_twist(bot as MobileRobot, linear_mps as Num, angular_radps as Num) as WheelSpeeds
  Safety.assert_motion_allowed(bot.guard).
  let v as Num be Core.clamp_num(linear_mps, 0.0 - bot.guard.limits.max_linear_mps, bot.guard.limits.max_linear_mps).
  let w as Num be Core.clamp_num(angular_radps, 0.0 - bot.guard.limits.max_angular_radps, bot.guard.limits.max_angular_radps).
  let twist as Twist2D be Twist2D { linear_mps: v, angular_radps: w }.
  let ws as WheelSpeeds be Kinematics.diff_ik(bot.kin, twist).
  let left_cmd as Num be ws.left_radps / bot.kin.max_wheel_radps.
  let right_cmd as Num be ws.right_radps / bot.kin.max_wheel_radps.
  let actual_l as Num be Actuators.motor_set_speed(bot.left_motor, left_cmd).
  let actual_r as Num be Actuators.motor_set_speed(bot.right_motor, right_cmd).
  let actual_ws as WheelSpeeds be WheelSpeeds { left_radps: actual_l * bot.kin.max_wheel_radps, right_radps: actual_r * bot.kin.max_wheel_radps }.
  set bot.twist to Kinematics.diff_fk(bot.kin, actual_ws).
  return actual_ws.
end

function move_linear(bot as MobileRobot, speed_mps as Num) as WheelSpeeds
  return drive_twist(bot, speed_mps, 0.0).
end

function rotate_in_place(bot as MobileRobot, angular_radps as Num) as WheelSpeeds
  return drive_twist(bot, 0.0, angular_radps).
end

# One closed-loop waypoint navigation step toward (tx, ty). In measured mode
# the caller must supply encoder deltas with update_pose_from_encoders; this
# function deliberately does not integrate commanded twist as a substitute.
# Returns true once within tolerance_m.
function step_toward(bot as MobileRobot, tx as Num, ty as Num, tolerance_m as Num, dt_s as Num) as Bool
  Safety.assert_motion_allowed(bot.guard).
  Core.require_finite(tx, "target x").
  Core.require_finite(ty, "target y").
  Core.require_finite(tolerance_m, "tolerance_m").
  let dt as Num be Core.require_finite(dt_s, "dt_s").
  if tolerance_m < 0.0 or dt <= 0.0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "tolerance_m must be >= 0 and dt_s must be > 0").
  end
  if not bot.encoder_feedback then
    Core.raise_robotics(Core.ERR_UNSUPPORTED, "step_toward requires measured encoder feedback or the explicit simulated pose model").
  end
  let dist as Num be Kinematics.distance_2d(bot.pose, tx, ty).
  if dist <= tolerance_m then
    stop(bot).
    return true.
  end
  let target_hdg as Num be Kinematics.bearing_2d(bot.pose, tx, ty).
  let hdg_err as Num be Core.normalize_angle(target_hdg - bot.pose.theta).
  let w_cmd as Num be Control.pid_update(bot.heading_pid, hdg_err, 0.0, dt).
  let v_cmd as Num be Control.pid_update(bot.linear_pid, dist, 0.0, dt).
  # Slow down linear motion sharply when facing away from the waypoint.
  let align as Num be Math.max_num(0.0, Math.cos(hdg_err)).
  set v_cmd to v_cmd * align.
  drive_twist(bot, v_cmd, w_cmd).
  if bot.simulated_pose then
    simulate_pose_step(bot, dt).
  end
  return false.
end
