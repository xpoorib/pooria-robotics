# Robot movement abstractions for differential-drive mobile robots.
use Math.
use "Actuators".
use "Control".
use "Core".
use "Kinematics".
use "Safety".

type MobileRobot { name as Text, kin as DiffDriveConfig, guard as SafetyGuard, left_motor as DcMotor, right_motor as DcMotor, pose as Pose2D, twist as Twist2D, heading_pid as PID, linear_pid as PID }

function new_mobile_robot(name as Text, kin as DiffDriveConfig, guard as SafetyGuard, left_motor as DcMotor, right_motor as DcMotor) as MobileRobot
  let hp as PID be Control.new_pid(2.2, 0.0, 0.15, 0.0 - guard.limits.max_angular_rps, guard.limits.max_angular_rps).
  let lp as PID be Control.new_pid(1.2, 0.0, 0.05, 0.0, guard.limits.max_linear_mps).
  return MobileRobot { name: name, kin: kin, guard: guard, left_motor: left_motor, right_motor: right_motor, pose: Pose2D { x: 0.0, y: 0.0, theta: 0.0 }, twist: Twist2D { linear_mps: 0.0, angular_rps: 0.0 }, heading_pid: hp, linear_pid: lp }.
end

function stop(bot as MobileRobot) as Void
  Actuators.motor_coast(bot.left_motor).
  Actuators.motor_coast(bot.right_motor).
  set bot.twist to Twist2D { linear_mps: 0.0, angular_rps: 0.0 }.
end

function brake(bot as MobileRobot) as Void
  Actuators.motor_brake(bot.left_motor).
  Actuators.motor_brake(bot.right_motor).
  set bot.twist to Twist2D { linear_mps: 0.0, angular_rps: 0.0 }.
end

function drive_twist(bot as MobileRobot, linear_mps as Num, angular_rps as Num) as WheelSpeeds
  Safety.assert_motion_allowed(bot.guard).
  let v as Num be Core.clamp_num(linear_mps, 0.0 - bot.guard.limits.max_linear_mps, bot.guard.limits.max_linear_mps).
  let w as Num be Core.clamp_num(angular_rps, 0.0 - bot.guard.limits.max_angular_rps, bot.guard.limits.max_angular_rps).
  let twist as Twist2D be Twist2D { linear_mps: v, angular_rps: w }.
  let ws as WheelSpeeds be Kinematics.diff_ik(bot.kin, twist).
  let left_cmd as Num be ws.left_rps / bot.kin.max_wheel_rps.
  let right_cmd as Num be ws.right_rps / bot.kin.max_wheel_rps.
  let actual_l as Num be Actuators.motor_set_speed(bot.left_motor, left_cmd).
  let actual_r as Num be Actuators.motor_set_speed(bot.right_motor, right_cmd).
  let actual_ws as WheelSpeeds be WheelSpeeds { left_rps: actual_l * bot.kin.max_wheel_rps, right_rps: actual_r * bot.kin.max_wheel_rps }.
  set bot.twist to Kinematics.diff_fk(bot.kin, actual_ws).
  return actual_ws.
end

function move_linear(bot as MobileRobot, speed_mps as Num) as WheelSpeeds
  return drive_twist(bot, speed_mps, 0.0).
end

function rotate_in_place(bot as MobileRobot, angular_rps as Num) as WheelSpeeds
  return drive_twist(bot, 0.0, angular_rps).
end

# One closed-loop waypoint navigation step toward (tx, ty).
# Returns true once within tolerance_m.
function step_toward(bot as MobileRobot, tx as Num, ty as Num, tolerance_m as Num, dt_s as Num) as Bool
  Safety.assert_motion_allowed(bot.guard).
  let dist as Num be Kinematics.distance_2d(bot.pose, tx, ty).
  if dist <= tolerance_m then
    stop(bot).
    return true.
  end
  let target_hdg as Num be Kinematics.bearing_2d(bot.pose, tx, ty).
  let hdg_err as Num be Core.normalize_angle(target_hdg - bot.pose.theta).
  let w_cmd as Num be Control.pid_update(bot.heading_pid, hdg_err, 0.0, dt_s).
  let v_cmd as Num be Control.pid_update(bot.linear_pid, dist, 0.0, dt_s).
  # Slow down linear motion sharply when facing away from the waypoint.
  let align as Num be Math.max_num(0.0, Math.cos(hdg_err)).
  set v_cmd to v_cmd * align.
  drive_twist(bot, v_cmd, w_cmd).
  set bot.pose to Kinematics.integrate_pose(bot.pose, bot.twist, dt_s).
  return false.
end
