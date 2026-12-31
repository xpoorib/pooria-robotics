# Example 04: Simulated 2-DOF Planar & 3-DOF Articulated Robotic Arm
use Conversion.
use "../src/Core.por".
use "../src/Kinematics.por".
use "../src/Safety.por".
use "../src/Sim.por".

print("=== POORIA Robotics: Example 04 - Simulated Robotic Arm ===").
let guard as SafetyGuard be Safety.new_guard(Safety.default_limits()).
let cfg2 as Arm2DConfig be Kinematics.new_arm_2d(0.25, 0.2, -10.0, 170.0, -150.0, 150.0).
let arm as SimArm2D be Sim.new_sim_arm_2d(cfg2, guard).
# 1. Pick-and-place waypoints in 2D workspace.
let waypoints as List[Any] be [{ "name": "home", "x": 0.3, "y": 0.15 }, { "name": "pick", "x": 0.22, "y": 0.28 }, { "name": "place", "x": 0.12, "y": 0.32 }].
for wp in waypoints do
  let w as Map[Any, Any] be Conversion.expect_map(wp).
  let wname as Text be Conversion.expect_text(w["name"]).
  let tx as Num be Conversion.expect_num(w["x"]).
  let ty as Num be Conversion.expect_num(w["y"]).
  let res as Map[Any, Any] be Sim.arm_move_to_xy(arm, tx, ty, false).
  assert(Core.is_ok(res), "waypoint must be reachable").
  for step from 1 to 120 do
    Sim.arm_step(arm, 0.02).
  end
  let ee as Point2D be Sim.arm_end_effector(arm).
  print("[" + wname + "] target=(" + to_text(tx) + ", " + to_text(ty) + ") actual=(" + to_text(ee.x) + ", " + to_text(ee.y) + ") q=(" + to_text(arm.q1_deg) + ", " + to_text(arm.q2_deg) + ") deg").
end
# 2. Verify unreachable target is safely rejected.
let bad_ik as Map[Any, Any] be Sim.arm_move_to_xy(arm, 0.9, 0.9, false).
print("Unreachable (0.90, 0.90) rejected: " + to_text(not Core.is_ok(bad_ik))).
# 3. 3-DOF articulated arm FK/IK check.
let cfg3 as Arm3DConfig be Kinematics.new_arm_3d(0.1, 0.25, 0.2).
let ik3 as Map[Any, Any] be Kinematics.arm_3d_ik(cfg3, 0.2, 0.15, 0.28, false).
let j3 as Map[Any, Any] be Conversion.expect_map(Core.unwrap(ik3)).
let fk3 as Point3D be Kinematics.arm_3d_fk(cfg3, Conversion.expect_num(j3["yaw_deg"]), Conversion.expect_num(j3["q1_deg"]), Conversion.expect_num(j3["q2_deg"])).
print("3-DOF IK->FK: (" + to_text(fk3.x) + ", " + to_text(fk3.y) + ", " + to_text(fk3.z) + ") m").
# 4. E-stop freezes arm targets immediately.
Safety.trigger_estop(guard, "operator demo stop").
print("E-stop latched: " + to_text(guard.estop_active)).
print("Done.").
