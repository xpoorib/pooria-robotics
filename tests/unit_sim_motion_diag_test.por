# Unit tests: World simulation, ultrasonic raycast, mobile robot navigation, arm sim, Diagnostics.
use Conversion.
use "../src/Actuators.por".
use "../src/Core.por".
use "../src/Diagnostics.por".
use "../src/Hal.por".
use "../src/Kinematics.por".
use "../src/Motion.por".
use "../src/Robotics.por".
use "../src/Safety.por".
use "../src/Sim.por".

let dev as HalDevice be Robotics.sim_device().
let guard as SafetyGuard be Robotics.default_safety().
# Diagnostics self-test.
let diag as Map[Any, Any] be Robotics.diagnose(dev, guard).
assert(Conversion.expect_bool(diag["ok"]), "diagnostics ok").
assert(not Conversion.expect_bool(Robotics.capabilities()["direct_mcu_pooria_execution"]), "honest direct MCU claim").
assert(len(Robotics.boards()) >= 5, "board compatibility matrix populated").
# 2D world obstacle raycast & collision estop.
let world as World2D be Sim.new_world_2d(4.0, 4.0).
Sim.add_obstacle(world, 1.0, 0.0, 1.5, 1.0).
let ray_d as Num be Sim.raycast_distance_m(world, Pose2D { x: 0.2, y: 0.5, theta: 0.0 }, 0.0, 3.0).
assert(ray_d > 0.75 and ray_d < 0.85, "raycast hits obstacle at ~0.8m").
# Waypoint navigation converges.
let m_l as DcMotor be Actuators.new_dc_motor("L", dev, guard, 12, 5, 6, false, 1000).
let m_r as DcMotor be Actuators.new_dc_motor("R", dev, guard, 13, 23, 24, false, 1000).
let kin as DiffDriveConfig be Kinematics.new_diff_drive(0.033, 0.16, 15.0).
let bot as MobileRobot be Motion.new_mobile_robot("test-bot", kin, guard, m_l, m_r).
set bot.pose to Pose2D { x: 0.2, y: 0.2, theta: 0.0 }.
let arrived as Bool be false.
for tick from 1 to 250 do
  if not arrived then
    set arrived to Motion.step_toward(bot, 1.0, 0.6, 0.08, 0.05).
  end
end
assert(arrived, "mobile robot arrived at waypoint").
# Collision triggers estop.
set bot.pose to Pose2D { x: 0.99, y: 0.5, theta: 0.0 }.
Motion.drive_twist(bot, 0.5, 0.0).
let col_res as Map[Any, Any] be Sim.step_robot_world(world, bot, 0.1).
assert(not Core.is_ok(col_res) and guard.estop_active, "collision latches estop").
# 2-DOF simulated arm converges to XY target and freezes on estop.
let arm_guard as SafetyGuard be Safety.new_guard(Safety.default_limits()).
let cfg2 as Arm2DConfig be Kinematics.new_arm_2d(0.25, 0.2, -10.0, 170.0, -150.0, 150.0).
let arm as SimArm2D be Sim.new_sim_arm_2d(cfg2, arm_guard).
assert(Core.is_ok(Sim.arm_move_to_xy(arm, 0.25, 0.25, false)), "arm target ok").
for i from 1 to 160 do
  Sim.arm_step(arm, 0.02).
end
let ee as Point2D be Sim.arm_end_effector(arm).
assert(Core.approx_eq(ee.x, 0.25, 0.01) and Core.approx_eq(ee.y, 0.25, 0.01), "arm reached target XY").
Safety.trigger_estop(arm_guard, "arm safety stop").
let prev_q1 as Num be arm.q1_deg.
Sim.arm_step(arm, 0.02).
assert(Core.approx_eq(arm.q1_deg, prev_q1, 0.0001), "arm frozen on estop").
print("unit_sim_motion_diag_test: PASS").
