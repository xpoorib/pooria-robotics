# Example 06: IoT Device Management, Diagnostics, and MQTT 3.1.1 Telemetry
use Conversion.
use "../src/Core.por".
use "../src/Diagnostics.por".
use "../src/Hal.por".
use "../src/Iot.por".
use "../src/Mqtt.por".
use "../src/Safety.por".

print("=== POORIA Robotics: Example 06 - IoT & MQTT Telemetry ===").
let dev as HalDevice be Hal.new_sim(Hal.profile_esp32()).
let guard as SafetyGuard be Safety.new_guard(Safety.default_limits()).
# 1. Self-test diagnostics.
let report as Map[Any, Any] be Diagnostics.self_test(dev, guard).
print("Diagnostics OK: " + to_text(report["ok"])).
# 2. IoT registry & desired/reported device shadow.
let reg as DeviceRegistry be Iot.new_registry().
let t0 as Int be Core.monotonic_ms().
let node as Map[Any, Any] be Iot.register(reg, "arm-01", "Lab Arm 01", "esp32-devkit", "0.1.0", ["move", "home", "read_temp"], 5000).
Iot.set_desired(node, "led", true).
Iot.set_desired(node, "sample_hz", 20).
Iot.report_state(node, "led", true, t0 + 100).
Iot.record_telemetry(node, "temp_c", 27.4, t0 + 150).
print("Shadow delta: " + to_text(Iot.shadow_delta(node))).
# 3. Safe command gating.
let ok_cmd as Map[Any, Any] be Iot.validate_command(node, { "action": "move" }, false).
let bad_cmd as Map[Any, Any] be Iot.validate_command(node, { "action": "move" }, true).
print("Move allowed (normal)=" + to_text(Core.is_ok(ok_cmd)) + " (estop)=" + to_text(Core.is_ok(bad_cmd))).
# 4. MQTT 3.1.1 wildcard pub/sub over simulated broker.
let broker as MqttBrokerSim be Mqtt.new_sim_broker().
let pub_c as MqttClient be Mqtt.new_sim_client("node-pub", broker).
let sub_c as MqttClient be Mqtt.new_sim_client("dashboard", broker).
Mqtt.connect(pub_c, "", "").
Mqtt.connect(sub_c, "", "").
Mqtt.subscribe(sub_c, "lab/+/temp", 0).
Mqtt.publish(pub_c, "lab/arm-01/temp", "27.4", 0, true).
let msg_res as Map[Any, Any] be Mqtt.poll_message(sub_c, 100).
let msg as Map[Any, Any] be Conversion.expect_map(Core.unwrap(msg_res)).
print("MQTT received topic=" + to_text(msg["topic"]) + " payload=" + to_text(msg["payload"])).
print("Done.").
