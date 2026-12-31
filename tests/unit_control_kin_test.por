# Unit tests: PID controller, filters, differential drive FK/IK/odometry, 2-DOF & 3-DOF arm FK/IK.
use Conversion.
use Math.
use "../src/Control.por".
use "../src/Core.por".
use "../src/Kinematics.por".

# PID step response converges on simple first-order plant.
let pid as PID be Control.new_pid(3.0, 2.5, 0.1, -15.0, 15.0).
let x as Num be 0.0.
for i from 1 to 350 do
  let u as Num be Control.pid_update(pid, 5.0, x, 0.02).
  set x to x + (u - x) * 0.05.
end
assert(Core.approx_eq(x, 5.0, 0.05), "PID converged to setpoint 5.0").
# PID anti-windup prevents runaway integral during saturation.
let pid_sat as PID be Control.new_pid(0.0, 5.0, 0.0, -1.0, 1.0).
Control.set_pid_integral_limits(pid_sat, -1.0, 1.0).
for i from 1 to 50 do
  Control.pid_update(pid_sat, 100.0, 0.0, 0.1).
end
assert(pid_sat.integral <= 1.0, "anti-windup clamped integral").
# Low-pass and complementary filter.
let lpf as LowPassFilter be Control.new_low_pass(0.5).
assert(Control.low_pass_update(lpf, 10.0) == 10.0, "LPF init").
assert(Core.approx_eq(Control.low_pass_update(lpf, 20.0), 15.0, 0.001), "LPF step").
let cf as ComplementaryFilter be Control.new_complementary(0.95).
Control.complementary_update(cf, 0.0, 0.0, 0.01).
let ang as Num be Control.complementary_update(cf, 0.0, 100.0, 0.01).
assert(Core.approx_eq(ang, 0.95, 0.01), "complementary fusion").
# Differential-drive FK <-> IK round-trip + scaling.
let dd as DiffDriveConfig be Kinematics.new_diff_drive(0.05, 0.2, 12.0).
let twist_in as Twist2D be Twist2D { linear_mps: 0.4, angular_radps: 1.0 }.
let ws as WheelSpeeds be Kinematics.diff_ik(dd, twist_in).
let twist_out as Twist2D be Kinematics.diff_fk(dd, ws).
assert(Core.approx_eq(twist_out.linear_mps, 0.4, 0.0001), "diff FK/IK linear round-trip").
assert(Core.approx_eq(twist_out.angular_radps, 1.0, 0.0001), "diff FK/IK angular round-trip").
let fast as WheelSpeeds be Kinematics.diff_ik(dd, Twist2D { linear_mps: 5.0, angular_radps: 2.0 }).
assert(Math.abs_num(fast.left_radps) <= 12.0001 and Math.abs_num(fast.right_radps) <= 12.0001, "diff IK wheel cap").
# Straight-line odometry.
let p0 as Pose2D be Pose2D { x: 0.0, y: 0.0, theta: 0.0 }.
let p1 as Pose2D be Kinematics.integrate_pose(p0, Twist2D { linear_mps: 1.0, angular_radps: 0.0 }, 0.5).
assert(Core.approx_eq(p1.x, 0.5, 0.0001) and Core.approx_eq(p1.y, 0.0, 0.0001), "odometry straight").
# Encoder deltas are radians and drive odometry independently of commands.
let encoder_pose as Pose2D be Kinematics.integrate_pose_from_wheel_deltas(p0, dd, 2.0, 2.0).
assert(Core.approx_eq(encoder_pose.x, 0.1, 0.0001) and Core.approx_eq(encoder_pose.theta, 0.0, 0.0001), "encoder delta straight odometry").
let encoder_turn as Pose2D be Kinematics.integrate_pose_from_wheel_deltas(p0, dd, -1.0, 1.0).
assert(encoder_turn.theta > 0.0 and Core.approx_eq(encoder_turn.x, 0.0, 0.0001), "encoder delta turning odometry").
# 2-DOF planar arm FK <-> IK round-trip + unreachable check.
let arm2 as Arm2DConfig be Kinematics.new_arm_2d(0.3, 0.2, -180.0, 180.0, -180.0, 180.0).
let ik2 as Map[Any, Any] be Kinematics.arm_2d_ik(arm2, 0.25, 0.25, false).
assert(Core.is_ok(ik2), "2-DOF reachable IK").
let j2 as Map[Any, Any] be Conversion.expect_map(Core.unwrap(ik2)).
let ee2 as Point2D be Kinematics.arm_2d_fk(arm2, Conversion.expect_num(j2["q1_deg"]), Conversion.expect_num(j2["q2_deg"])).
assert(Core.approx_eq(ee2.x, 0.25, 0.0001) and Core.approx_eq(ee2.y, 0.25, 0.0001), "2-DOF IK->FK exact").
assert(not Core.is_ok(Kinematics.arm_2d_ik(arm2, 0.9, 0.0, false)), "2-DOF unreachable rejected").
assert(not Core.is_ok(Kinematics.arm_2d_ik(arm2, 0.01, 0.01, false)), "2-DOF inner workspace rejected").
# 3-DOF arm FK <-> IK round-trip.
let arm3 as Arm3DConfig be Kinematics.new_arm_3d(0.1, 0.25, 0.2).
let ik3 as Map[Any, Any] be Kinematics.arm_3d_ik(arm3, 0.2, 0.15, 0.3, false).
assert(Core.is_ok(ik3), "3-DOF reachable IK").
let j3 as Map[Any, Any] be Conversion.expect_map(Core.unwrap(ik3)).
let ee3 as Point3D be Kinematics.arm_3d_fk(arm3, Conversion.expect_num(j3["yaw_deg"]), Conversion.expect_num(j3["q1_deg"]), Conversion.expect_num(j3["q2_deg"])).
assert(Core.approx_eq(ee3.x, 0.2, 0.0001) and Core.approx_eq(ee3.y, 0.15, 0.0001) and Core.approx_eq(ee3.z, 0.3, 0.0001), "3-DOF IK->FK exact").
print("unit_control_kin_test: PASS").
