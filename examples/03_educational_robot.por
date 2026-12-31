# Example 03: Small Educational Differential-Drive Robot (Simulation)
use JSON.
use "../src/Actuators.por".
use "../src/Core.por".
use "../src/Hal.por".
use "../src/Kinematics.por".
use "../src/Motion.por".
use "../src/Mqtt.por".
use "../src/Safety.por".
use "../src/Sim.por".

print("=== POORIA Robotics: Example 03 - Educational Mobile Robot ===").
let board as HalDevice be Hal.new_sim(Hal.profile_raspberry_pi()).
let guard as SafetyGuard be Safety.new_guard(Safety.strict_limits(0.8, 2.5, 5000)).
let m_left as DcMotor be Actuators.new_dc_motor("left", board, guard, 12, 5, 6, false, 1000).
let m_right as DcMotor be Actuators.new_dc_motor("right", board, guard, 13, 23, 24, false, 1000).
let kin as DiffDriveConfig be Kinematics.new_diff_drive(0.033, 0.16, 15.0).
let bot as MobileRobot be Motion.new_mobile_robot("edu-bot-1", kin, guard, m_left, m_right).
# Build a 4m x 3m arena with one central obstacle box.
let world as World2D be Sim.new_world_2d(4.0, 3.0).
Sim.add_obstacle(world, 1.8, 1.2, 2.2, 1.8).
set bot.pose to Pose2D { x: 0.3, y: 0.3, theta: 0.0 }.
# Connect simulated MQTT telemetry broker.
let broker as MqttBrokerSim be Mqtt.new_sim_broker().
let mq as MqttClient be Mqtt.new_sim_client("edu-bot-1", broker).
Mqtt.connect(mq, "", "").
# Navigate toward waypoint (1.4, 0.8) while polling front rangefinder raycast.
let reached as Bool be false.
let ticks as Int be 0.
while not reached and ticks < 200 do
  set ticks to ticks + 1.
  let front_m as Num be Sim.raycast_distance_m(world, bot.pose, 0.0, 2.0).
  if front_m < 0.25 then
    Safety.trigger_estop(guard, "obstacle closer than 0.25m").
    break.
  end
  set reached to Motion.step_toward(bot, 1.4, 0.8, 0.06, 0.05).
  if ticks % 40 == 0 or reached then
    let tel as Text be JSON.stringify({ "tick": ticks, "x": bot.pose.x, "y": bot.pose.y, "theta": bot.pose.theta, "front_m": front_m }).
    Mqtt.publish(mq, "robots/edu-bot-1/pose", tel, 0, false).
    print("tick=" + to_text(ticks) + " pose=(" + to_text(bot.pose.x) + ", " + to_text(bot.pose.y) + ") front=" + to_text(front_m) + "m").
  end
end
Motion.stop(bot).
print("Reached waypoint: " + to_text(reached) + " | estop=" + to_text(guard.estop_active)).
print("Published MQTT frames: " + to_text(len(broker.inbox))).
print("Done.").
