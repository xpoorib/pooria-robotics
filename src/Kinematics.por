# Kinematics module: 2D pose, differential-drive FK/IK & odometry,
# 2-DOF planar arm FK/IK, and 3-DOF arm (yaw + 2-link) FK/IK.
use Conversion.
use Math.
use "Core.por".

type Pose2D { x as Num, y as Num, theta as Num }

type WheelSpeeds { left_radps as Num, right_radps as Num }

type Twist2D { linear_mps as Num, angular_radps as Num }

type DiffDriveConfig { wheel_radius_m as Num, wheel_base_m as Num, max_wheel_radps as Num }

type Arm2DConfig { l1_m as Num, l2_m as Num, q1_min_deg as Num, q1_max_deg as Num, q2_min_deg as Num, q2_max_deg as Num }

type Arm3DConfig { base_height_m as Num, l1_m as Num, l2_m as Num, yaw_min_deg as Num, yaw_max_deg as Num, q1_min_deg as Num, q1_max_deg as Num, q2_min_deg as Num, q2_max_deg as Num }

type Point2D { x as Num, y as Num }

type Point3D { x as Num, y as Num, z as Num }

type Arm2DJoints { q1_deg as Num, q2_deg as Num }

type Arm3DJoints { yaw_deg as Num, q1_deg as Num, q2_deg as Num }

function new_diff_drive(wheel_radius_m as Num, wheel_base_m as Num, max_wheel_radps as Num) as DiffDriveConfig
  Core.require_finite(wheel_radius_m, "wheel_radius_m").
  Core.require_finite(wheel_base_m, "wheel_base_m").
  Core.require_finite(max_wheel_radps, "max_wheel_radps").
  if wheel_radius_m <= 0.0 or wheel_base_m <= 0.0 or max_wheel_radps <= 0.0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "diff drive dimensions and max_wheel_radps must be > 0").
  end
  return DiffDriveConfig { wheel_radius_m: wheel_radius_m, wheel_base_m: wheel_base_m, max_wheel_radps: max_wheel_radps }.
end

# Inverse kinematics: body twist (v m/s, omega rad/s) -> wheel speeds (rad/s).
function diff_ik(cfg as DiffDriveConfig, twist as Twist2D) as WheelSpeeds
  let v as Num be Core.require_finite(twist.linear_mps, "linear_mps").
  let w as Num be Core.require_finite(twist.angular_radps, "angular_radps").
  let wl as Num be (v - w * cfg.wheel_base_m * 0.5) / cfg.wheel_radius_m.
  let wr as Num be (v + w * cfg.wheel_base_m * 0.5) / cfg.wheel_radius_m.
  # Preserve curvature when scaling down to max wheel speed.
  let peak as Num be Math.max_num(Math.abs_num(wl), Math.abs_num(wr)).
  if peak > cfg.max_wheel_radps then
    let scale as Num be cfg.max_wheel_radps / peak.
    set wl to wl * scale.
    set wr to wr * scale.
  end
  return WheelSpeeds { left_radps: wl, right_radps: wr }.
end

# Forward kinematics: wheel angular speeds (rad/s) -> body twist.
function diff_fk(cfg as DiffDriveConfig, wheels as WheelSpeeds) as Twist2D
  let left as Num be Core.require_finite(wheels.left_radps, "left_radps").
  let right as Num be Core.require_finite(wheels.right_radps, "right_radps").
  let vl as Num be left * cfg.wheel_radius_m.
  let vr as Num be right * cfg.wheel_radius_m.
  return Twist2D { linear_mps: (vl + vr) * 0.5, angular_radps: (vr - vl) / cfg.wheel_base_m }.
end

# Midpoint odometry integration step over dt_s seconds. Twist and wheel
# angular quantities are radians/second, never revolutions/second.
function integrate_pose(pose as Pose2D, twist as Twist2D, dt_s as Num) as Pose2D
  let v as Num be Core.require_finite(twist.linear_mps, "linear_mps").
  let w as Num be Core.require_finite(twist.angular_radps, "angular_radps").
  let dt as Num be Core.require_finite(dt_s, "dt_s").
  if dt < 0.0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "dt_s must be >= 0").
  end
  if dt == 0.0 then
    return Pose2D { x: pose.x, y: pose.y, theta: pose.theta }.
  end
  let mid_theta as Num be pose.theta + 0.5 * w * dt.
  return Pose2D { x: pose.x + v * Math.cos(mid_theta) * dt, y: pose.y + v * Math.sin(mid_theta) * dt, theta: Core.normalize_angle(pose.theta + w * dt) }.
end

# Integrate measured wheel-angle deltas (radians, not revolutions). This is
# the encoder/odometry path; it does not consult motor commands.
function integrate_pose_from_wheel_deltas(pose as Pose2D, cfg as DiffDriveConfig, left_delta_rad as Num, right_delta_rad as Num) as Pose2D
  let left as Num be Core.require_finite(left_delta_rad, "left_delta_rad").
  let right as Num be Core.require_finite(right_delta_rad, "right_delta_rad").
  let left_distance as Num be left * cfg.wheel_radius_m.
  let right_distance as Num be right * cfg.wheel_radius_m.
  let distance as Num be (left_distance + right_distance) * 0.5.
  let delta_theta as Num be (right_distance - left_distance) / cfg.wheel_base_m.
  let mid_theta as Num be pose.theta + delta_theta * 0.5.
  return Pose2D { x: pose.x + distance * Math.cos(mid_theta), y: pose.y + distance * Math.sin(mid_theta), theta: Core.normalize_angle(pose.theta + delta_theta) }.
end

function distance_2d(a as Pose2D, target_x as Num, target_y as Num) as Num
  let dx as Num be target_x - a.x.
  let dy as Num be target_y - a.y.
  return Math.sqrt(dx * dx + dy * dy).
end

function bearing_2d(a as Pose2D, target_x as Num, target_y as Num) as Num
  return Math.atan2(target_y - a.y, target_x - a.x).
end

# 2-DOF planar arm.
function new_arm_2d(l1_m as Num, l2_m as Num, q1_min as Num, q1_max as Num, q2_min as Num, q2_max as Num) as Arm2DConfig
  if l1_m <= 0.0 or l2_m <= 0.0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "arm link lengths must be > 0").
  end
  return Arm2DConfig { l1_m: l1_m, l2_m: l2_m, q1_min_deg: q1_min, q1_max_deg: q1_max, q2_min_deg: q2_min, q2_max_deg: q2_max }.
end

function arm_2d_fk(cfg as Arm2DConfig, q1_deg as Num, q2_deg as Num) as Point2D
  let q1 as Num be Core.deg_to_rad(q1_deg).
  let q2 as Num be Core.deg_to_rad(q2_deg).
  let x as Num be cfg.l1_m * Math.cos(q1) + cfg.l2_m * Math.cos(q1 + q2).
  let y as Num be cfg.l1_m * Math.sin(q1) + cfg.l2_m * Math.sin(q1 + q2).
  return Point2D { x: x, y: y }.
end

function arm_2d_elbow(cfg as Arm2DConfig, q1_deg as Num) as Point2D
  let q1 as Num be Core.deg_to_rad(q1_deg).
  return Point2D { x: cfg.l1_m * Math.cos(q1), y: cfg.l1_m * Math.sin(q1) }.
end

function arm_2d_ik_raw(cfg as Arm2DConfig, x as Num, y as Num, elbow_up as Bool) as Map[Any, Any]
  Core.require_finite(x, "x").
  Core.require_finite(y, "y").
  let r2 as Num be x * x + y * y.
  let r as Num be Math.sqrt(r2).
  let r_max as Num be cfg.l1_m + cfg.l2_m.
  let r_min as Num be Math.abs_num(cfg.l1_m - cfg.l2_m).
  if r > r_max + 1e-06 or r < r_min - 1e-06 then
    return Core.err_result(Core.ERR_LIMIT, "target unreachable: r=" + to_text(r) + " outside [" + to_text(r_min) + ", " + to_text(r_max) + "]").
  end
  let cos_q2 as Num be Core.clamp_num((r2 - cfg.l1_m * cfg.l1_m - cfg.l2_m * cfg.l2_m) / (2.0 * cfg.l1_m * cfg.l2_m), -1.0, 1.0).
  let q2 as Num be Core.acos(cos_q2).
  if elbow_up then
    set q2 to 0.0 - q2.
  end
  let k1 as Num be cfg.l1_m + cfg.l2_m * Math.cos(q2).
  let k2 as Num be cfg.l2_m * Math.sin(q2).
  let q1 as Num be Math.atan2(y, x) - Math.atan2(k2, k1).
  let q1_deg as Num be Core.rad_to_deg(Core.normalize_angle(q1)).
  let q2_deg as Num be Core.rad_to_deg(Core.normalize_angle(q2)).
  if q1_deg < cfg.q1_min_deg or q1_deg > cfg.q1_max_deg then
    return Core.err_result(Core.ERR_LIMIT, "q1=" + to_text(q1_deg) + " deg outside joint limits").
  end
  if q2_deg < cfg.q2_min_deg or q2_deg > cfg.q2_max_deg then
    return Core.err_result(Core.ERR_LIMIT, "q2=" + to_text(q2_deg) + " deg outside joint limits").
  end
  return Core.ok_result({ "q1_deg": q1_deg, "q2_deg": q2_deg }).
end

# Analytical 2-DOF IK returning ok_result({"q1_deg": Num, "q2_deg": Num}) or err_result.
function arm_2d_ik(cfg as Arm2DConfig, x as Num, y as Num, elbow_up as Bool) as Map[Any, Any]
  return arm_2d_ik_raw(cfg, x, y, elbow_up).
end

# 3-DOF articulated arm (base yaw + shoulder + elbow).
function new_arm_3d(base_h as Num, l1_m as Num, l2_m as Num) as Arm3DConfig
  if base_h < 0.0 or l1_m <= 0.0 or l2_m <= 0.0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "invalid 3-DOF arm dimensions").
  end
  return Arm3DConfig { base_height_m: base_h, l1_m: l1_m, l2_m: l2_m, yaw_min_deg: -135.0, yaw_max_deg: 135.0, q1_min_deg: -10.0, q1_max_deg: 150.0, q2_min_deg: -150.0, q2_max_deg: 150.0 }.
end

function arm_3d_fk(cfg as Arm3DConfig, yaw_deg as Num, q1_deg as Num, q2_deg as Num) as Point3D
  let yaw as Num be Core.deg_to_rad(yaw_deg).
  let q1 as Num be Core.deg_to_rad(q1_deg).
  let q2 as Num be Core.deg_to_rad(q2_deg).
  let reach as Num be cfg.l1_m * Math.cos(q1) + cfg.l2_m * Math.cos(q1 + q2).
  let z as Num be cfg.base_height_m + cfg.l1_m * Math.sin(q1) + cfg.l2_m * Math.sin(q1 + q2).
  return Point3D { x: reach * Math.cos(yaw), y: reach * Math.sin(yaw), z: z }.
end

function arm_3d_ik(cfg as Arm3DConfig, x as Num, y as Num, z as Num, elbow_up as Bool) as Map[Any, Any]
  let yaw_deg as Num be Core.rad_to_deg(Math.atan2(y, x)).
  if yaw_deg < cfg.yaw_min_deg or yaw_deg > cfg.yaw_max_deg then
    return Core.err_result(Core.ERR_LIMIT, "yaw=" + to_text(yaw_deg) + " deg outside joint limits").
  end
  let reach as Num be Math.sqrt(x * x + y * y).
  let dz as Num be z - cfg.base_height_m.
  let pcfg as Arm2DConfig be new_arm_2d(cfg.l1_m, cfg.l2_m, cfg.q1_min_deg, cfg.q1_max_deg, cfg.q2_min_deg, cfg.q2_max_deg).
  let res as Map[Any, Any] be arm_2d_ik(pcfg, reach, dz, elbow_up).
  if not Core.is_ok(res) then
    return res.
  end
  let j2 as Map[Any, Any] be Conversion.expect_map(Core.unwrap(res)).
  return Core.ok_result({ "yaw_deg": yaw_deg, "q1_deg": Conversion.expect_num(j2["q1_deg"]), "q2_deg": Conversion.expect_num(j2["q2_deg"]) }).
end
