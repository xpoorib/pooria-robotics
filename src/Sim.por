# Hardware-independent simulation module:
#   - 2D world with rectangular box obstacles & ultrasonic raycast
#   - Differential-drive robot simulation step
#   - 2-DOF / 3-DOF robotic arm dynamics with PID joint tracking
use Collections.
use Conversion.
use Math.
use "Control.por".
use "Core.por".
use "Kinematics.por".
use "Motion.por".
use "Safety.por".

type BoxObstacle { x_min as Num, y_min as Num, x_max as Num, y_max as Num }

type World2D { width_m as Num, height_m as Num, obstacles as List[Any] }

type SimArm2D { cfg as Arm2DConfig, guard as SafetyGuard, q1_deg as Num, q2_deg as Num, target_q1_deg as Num, target_q2_deg as Num, pid1 as PID, pid2 as PID, max_joint_dps as Num }

function new_world_2d(width_m as Num, height_m as Num) as World2D
  return World2D { width_m: width_m, height_m: height_m, obstacles: [] }.
end

function add_obstacle(w as World2D, x_min as Num, y_min as Num, x_max as Num, y_max as Num) as Void
  Collections.push(w.obstacles, { "x_min": x_min, "y_min": y_min, "x_max": x_max, "y_max": y_max }).
end

function point_in_obstacle(w as World2D, x as Num, y as Num) as Bool
  if x < 0.0 or x > w.width_m or y < 0.0 or y > w.height_m then
    return true.
  end
  for obj in w.obstacles do
    let b as Map[Any, Any] be Conversion.expect_map(obj).
    let x0 as Num be Conversion.expect_num(b["x_min"]).
    let y0 as Num be Conversion.expect_num(b["y_min"]).
    let x1 as Num be Conversion.expect_num(b["x_max"]).
    let y1 as Num be Conversion.expect_num(b["y_max"]).
    if x >= x0 and x <= x1 and y >= y0 and y <= y1 then
      return true.
    end
  end
  return false.
end

# Casts a rangefinder ray from pose along pose.theta + sensor_yaw_rad up to max_range_m.
function raycast_distance_m(w as World2D, pose as Pose2D, sensor_yaw_rad as Num, max_range_m as Num) as Num
  let ang as Num be pose.theta + sensor_yaw_rad.
  let dx as Num be Math.cos(ang).
  let dy as Num be Math.sin(ang).
  let step as Num be 0.02.
  let d as Num be step.
  while d <= max_range_m do
    let px as Num be pose.x + dx * d.
    let py as Num be pose.y + dy * d.
    if point_in_obstacle(w, px, py) then
      return d.
    end
    set d to d + step.
  end
  return max_range_m.
end

function step_robot_world(w as World2D, bot as MobileRobot, dt_s as Num) as Map[Any, Any]
  # World simulation uses the explicit simulated encoder model, not a real
  # hardware pose update disguised as encoder feedback.
  let next_pose as Pose2D be Motion.simulate_pose_step(bot, dt_s).
  if point_in_obstacle(w, next_pose.x, next_pose.y) then
    Safety.trigger_estop(bot.guard, "simulated collision at (" + to_text(next_pose.x) + ", " + to_text(next_pose.y) + ")").
    Motion.brake(bot).
    return Core.err_result(Core.ERR_SAFETY, "collision detected").
  end
  set bot.pose to next_pose.
  return Core.ok_result(bot.pose).
end

# 2-DOF simulated robotic arm with PID joint velocity tracking & joint limits.
function new_sim_arm_2d(cfg as Arm2DConfig, guard as SafetyGuard) as SimArm2D
  let max_dps as Num be 120.0.
  let p1 as PID be Control.new_pid(6.0, 0.2, 0.15, 0.0 - max_dps, max_dps).
  let p2 as PID be Control.new_pid(6.0, 0.2, 0.15, 0.0 - max_dps, max_dps).
  let arm be SimArm2D { cfg: cfg, guard: guard, q1_deg: 0.0, q2_deg: 0.0, target_q1_deg: 0.0, target_q2_deg: 0.0, pid1: p1, pid2: p2, max_joint_dps: max_dps }.
  let stop_cb as Func be function() as Void
    set arm.target_q1_deg to arm.q1_deg.
      set arm.target_q2_deg to arm.q2_deg.
        Control.reset_pid(arm.pid1).
          Control.reset_pid(arm.pid2).
          end.
  Safety.on_estop(guard, stop_cb).
  return arm.
end

function arm_set_joint_target(arm as SimArm2D, q1_deg as Num, q2_deg as Num) as Map[Any, Any]
  Safety.assert_motion_allowed(arm.guard).
  if q1_deg < arm.cfg.q1_min_deg or q1_deg > arm.cfg.q1_max_deg then
    return Core.err_result(Core.ERR_LIMIT, "q1 out of limits").
  end
  if q2_deg < arm.cfg.q2_min_deg or q2_deg > arm.cfg.q2_max_deg then
    return Core.err_result(Core.ERR_LIMIT, "q2 out of limits").
  end
  set arm.target_q1_deg to q1_deg.
  set arm.target_q2_deg to q2_deg.
  return Core.ok_result(true).
end

function arm_move_to_xy(arm as SimArm2D, x as Num, y as Num, elbow_up as Bool) as Map[Any, Any]
  Safety.assert_motion_allowed(arm.guard).
  let ik as Map[Any, Any] be Kinematics.arm_2d_ik(arm.cfg, x, y, elbow_up).
  if not Core.is_ok(ik) then
    return ik.
  end
  let joints as Map[Any, Any] be Conversion.expect_map(Core.unwrap(ik)).
  return arm_set_joint_target(arm, Conversion.expect_num(joints["q1_deg"]), Conversion.expect_num(joints["q2_deg"])).
end

function arm_step(arm as SimArm2D, dt_s as Num) as Point2D
  if not arm.guard.estop_active then
    let v1 as Num be Control.pid_update(arm.pid1, arm.target_q1_deg, arm.q1_deg, dt_s).
    let v2 as Num be Control.pid_update(arm.pid2, arm.target_q2_deg, arm.q2_deg, dt_s).
    set arm.q1_deg to Core.clamp_num(arm.q1_deg + v1 * dt_s, arm.cfg.q1_min_deg, arm.cfg.q1_max_deg).
    set arm.q2_deg to Core.clamp_num(arm.q2_deg + v2 * dt_s, arm.cfg.q2_min_deg, arm.cfg.q2_max_deg).
  end
  return Kinematics.arm_2d_fk(arm.cfg, arm.q1_deg, arm.q2_deg).
end

function arm_end_effector(arm as SimArm2D) as Point2D
  return Kinematics.arm_2d_fk(arm.cfg, arm.q1_deg, arm.q2_deg).
end
