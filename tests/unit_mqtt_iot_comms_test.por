# Unit tests: MQTT 3.1.1 wire codec, topic wildcards, IoT device registry/shadow, Wi-Fi/BLE sim.
use Binary.
use Conversion.
use "../src/Comms.por".
use "../src/Core.por".
use "../src/Hal.por".
use "../src/Iot.por".
use "../src/Mqtt.por".

# MQTT 3.1.1 remaining length varint test vectors from OASIS spec.
assert(Binary.equal(Mqtt.encode_remaining_length(0), [0]), "varint 0").
assert(Binary.equal(Mqtt.encode_remaining_length(127), [127]), "varint 127").
assert(Binary.equal(Mqtt.encode_remaining_length(128), [128, 1]), "varint 128").
assert(Binary.equal(Mqtt.encode_remaining_length(16383), [255, 127]), "varint 16383").
let vr as Map[Any, Any] be Conversion.expect_map(Core.unwrap(Mqtt.decode_remaining_length([128, 1], 0))).
assert(Conversion.expect_int(vr["value"]) == 128 and Conversion.expect_int(vr["next"]) == 2, "varint decode 128").
# Exact CONNECT / PUBLISH / SUBSCRIBE / CONNACK / PINGREQ bytes.
let con_pkt as List[Any] be Mqtt.encode_connect("bot1", 60, true, "", "").
assert(con_pkt[0] == 16 and con_pkt[4] == 77 and con_pkt[8] == 4, "MQTT 3.1.1 CONNECT header").
let pub_pkt as List[Any] be Mqtt.encode_publish("r/1", "ok", 1, true, 7).
let pub_dec as Map[Any, Any] be Conversion.expect_map(Core.unwrap(Mqtt.decode_packet(pub_pkt))).
assert(Conversion.expect_int(pub_dec["type"]) == Mqtt.PKT_PUBLISH, "PUBLISH decode type").
assert(Conversion.expect_text(pub_dec["topic"]) == "r/1", "PUBLISH decode topic").
assert(Conversion.expect_text(pub_dec["payload"]) == "ok", "PUBLISH decode payload").
assert(Conversion.expect_int(pub_dec["qos"]) == 1, "PUBLISH decode qos").
assert(Conversion.expect_bool(pub_dec["retain"]), "PUBLISH decode retain").
assert(Conversion.expect_int(pub_dec["packet_id"]) == 7, "PUBLISH decode packet_id").
# MQTT payloads are bytes; non-UTF-8 data remains available without lossy text.
let binary_payload as List[Any] be [0, 128, 255, 65].
let binary_pkt as List[Any] be Mqtt.encode_publish_bytes("r/1", binary_payload, 0, false, 0).
let binary_dec as Map[Any, Any] be Conversion.expect_map(Core.unwrap(Mqtt.decode_packet(binary_pkt))).
assert(not Conversion.expect_bool(binary_dec["payload_utf8"]), "non-UTF-8 payload marked explicitly").
assert(Binary.equal(Conversion.expect_list(binary_dec["payload_bytes"]), binary_payload), "binary payload bytes preserved").
assert(Conversion.expect_text(binary_dec["payload_hex"]) == Binary.to_hex(binary_payload), "binary payload hex preserved").
let connack_dec as Map[Any, Any] be Conversion.expect_map(Core.unwrap(Mqtt.decode_packet([32, 2, 0, 0]))).
assert(Conversion.expect_int(connack_dec["return_code"]) == 0, "CONNACK ok").
assert(Binary.equal(Mqtt.encode_pingreq(), [192, 0]), "PINGREQ").
assert(Binary.equal(Mqtt.encode_disconnect(), [224, 0]), "DISCONNECT").
# Fragmented and coalesced TCP streams retain every byte.
let split_header as Map[Any, Any] be Conversion.expect_map(Core.unwrap(Mqtt.decode_stream_packet(Binary.slice(pub_pkt, 0, 1)))).
assert(not Conversion.expect_bool(split_header["complete"]), "split fixed header is incomplete").
let split_body as Map[Any, Any] be Conversion.expect_map(Core.unwrap(Mqtt.decode_stream_packet(Binary.slice(pub_pkt, 0, 4)))).
assert(not Conversion.expect_bool(split_body["complete"]), "split PUBLISH body is incomplete").
let split_rest as List[Any] be Binary.concat(Conversion.expect_list(split_body["remaining"]), Binary.slice(pub_pkt, 4, len(pub_pkt) - 4)).
let split_decoded as Map[Any, Any] be Conversion.expect_map(Core.unwrap(Mqtt.decode_stream_packet(split_rest))).
assert(Conversion.expect_bool(split_decoded["complete"]), "reassembled PUBLISH completes").
let coalesced as List[Any] be Binary.concat(pub_pkt, [32, 2, 0, 0]).
let first_stream as Map[Any, Any] be Conversion.expect_map(Core.unwrap(Mqtt.decode_stream_packet(coalesced))).
let first_packet as Map[Any, Any] be Conversion.expect_map(first_stream["packet"]).
assert(Conversion.expect_int(first_packet["type"]) == Mqtt.PKT_PUBLISH, "first coalesced packet decoded").
let remaining_stream as List[Any] be Conversion.expect_list(first_stream["remaining"]).
assert(Binary.equal(remaining_stream, [32, 2, 0, 0]), "trailing packet retained").
let second_stream as Map[Any, Any] be Conversion.expect_map(Core.unwrap(Mqtt.decode_stream_packet(remaining_stream))).
assert(Conversion.expect_bool(second_stream["complete"]), "trailing packet decoded separately").
assert(not Core.is_ok(Mqtt.decode_packet(Binary.concat(pub_pkt, [0]))), "decode_packet rejects trailing bytes").
assert(not Core.is_ok(Mqtt.decode_stream_packet([48, 128, 128, 128, 128, 0])), "overlong remaining length rejected").
assert(not Core.is_ok(Mqtt.decode_packet([64, 2, 0, 0])), "zero PUBACK id rejected").
# Wildcard matching.
assert(Mqtt.topic_matches("lab/+/temp", "lab/arm1/temp"), "single-level + match").
assert(not Mqtt.topic_matches("lab/+/temp", "lab/a/b/temp"), "+ single level only").
assert(Mqtt.topic_matches("lab/#", "lab/a/b/temp"), "multi-level # match").
assert(not Mqtt.topic_matches("lab/arm1", "lab/arm2"), "exact mismatch").
# Sim broker pub/sub + retained delivery.
let broker as MqttBrokerSim be Mqtt.new_sim_broker().
let pub_c as MqttClient be Mqtt.new_sim_client("p", broker).
let sub_c as MqttClient be Mqtt.new_sim_client("s", broker).
Mqtt.connect(pub_c, "", "").
Mqtt.connect(sub_c, "", "").
Mqtt.publish(pub_c, "bot/1/status", "ready", 0, true).
Mqtt.subscribe(sub_c, "bot/+/status", 0).
let rmsg as Map[Any, Any] be Conversion.expect_map(Core.unwrap(Mqtt.poll_message(sub_c, 50))).
assert(Conversion.expect_text(rmsg["payload"]) == "ready", "retained message delivered on subscribe").
# The public byte-publish API preserves non-UTF-8 payloads in the sim broker.
let binary_broker as MqttBrokerSim be Mqtt.new_sim_broker().
let binary_pub as MqttClient be Mqtt.new_sim_client("binary-pub", binary_broker).
let binary_sub as MqttClient be Mqtt.new_sim_client("binary-sub", binary_broker).
Mqtt.connect(binary_pub, "", "").
Mqtt.connect(binary_sub, "", "").
Mqtt.subscribe(binary_sub, "bot/binary", 0).
assert(Core.is_ok(Mqtt.publish_bytes(binary_pub, "bot/binary", binary_payload, 0, true)), "binary client publish").
let binary_msg as Map[Any, Any] be Conversion.expect_map(Core.unwrap(Mqtt.poll_message(binary_sub, 50))).
assert(not Conversion.expect_bool(binary_msg["payload_utf8"]), "client binary payload marked non-UTF-8").
assert(Binary.equal(Conversion.expect_list(binary_msg["payload_bytes"]), binary_payload), "client binary payload bytes preserved").
assert(Conversion.expect_text(binary_msg["payload_hex"]) == Binary.to_hex(binary_payload), "client binary payload hex preserved").
Mqtt.disconnect(binary_pub).
Mqtt.disconnect(binary_sub).
Mqtt.disconnect(pub_c).
Mqtt.disconnect(sub_c).
# IoT registry, shadow delta, staleness, command gating, OTA manifest validation.
let reg as DeviceRegistry be Iot.new_registry().
let d as Map[Any, Any] be Iot.register(reg, "dev-1", "Rover", "esp32-devkit", "0.1.0", ["drive", "sense"], 1000).
let t0 as Int be Conversion.expect_int(d["last_seen_ms"]).
assert(Iot.is_online(d, t0 + 500), "device online within window").
assert(not Iot.is_online(d, t0 + 1500), "device stale after window").
assert(not Iot.is_online(d, t0 - 1), "backward clock reading is not online").
let backwards_rejected as Bool be false.
attempt
  Iot.heartbeat(d, t0 - 1).
rescue e as Error
  set backwards_rejected to true.
end
assert(backwards_rejected, "backward heartbeat rejected").
Iot.set_desired(d, "speed", 0.5).
Iot.set_desired(d, "led", true).
Iot.report_state(d, "led", true, t0 + 1600).
let delta as Map[Any, Any] be Iot.shadow_delta(d).
assert(delta["speed"] == 0.5, "shadow delta shows unsynced desired").
assert(Core.is_ok(Iot.validate_command(d, { "action": "drive" }, false)), "capable command allowed").
assert(not Core.is_ok(Iot.validate_command(d, { "action": "fly" }, false)), "unknown capability rejected").
assert(not Core.is_ok(Iot.validate_command(d, { "action": "drive" }, true)), "estop blocks drive").
assert(Core.is_ok(Iot.validate_command(d, { "action": "estop" }, true)), "estop always allowed").
let good_ota as Map[Any, Any] be { "board_id": "esp32-devkit", "version": "0.2.0", "sha256": "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef", "signature": "ed25519:demo", "size_bytes": 123456 }.
assert(Core.is_ok(Iot.validate_ota_manifest(good_ota)), "valid OTA manifest structure").
let ota_check as Map[Any, Any] be Conversion.expect_map(Core.unwrap(Iot.validate_ota_manifest(good_ota))).
assert(Conversion.expect_bool(ota_check["fields_validated"]) and not Conversion.expect_bool(ota_check["signature_verified"]), "OTA structure is not signature verification").
set good_ota["sha256"] to "not-a-hex-sha256".
assert(not Core.is_ok(Iot.validate_ota_manifest(good_ota)), "non-hex OTA SHA rejected").
set good_ota["sha256"] to "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef".
set good_ota["signature"] to "".
assert(not Core.is_ok(Iot.validate_ota_manifest(good_ota)), "empty OTA signature rejected").
# Simulated Wi-Fi and BLE.
let sim as HalDevice be Hal.new_sim(Hal.profile_esp32()).
assert(len(Comms.wifi_scan(sim)) >= 1, "wifi scan returns APs").
assert(Core.is_ok(Comms.wifi_connect(sim, "POORIA-LAB", "secret")), "wifi connect").
assert(Conversion.expect_bool(Comms.wifi_status(sim)["connected"]), "wifi status connected").
Comms.wifi_disconnect(sim).
assert(len(Comms.ble_scan(sim, 1000)) >= 1, "ble scan returns devices").
assert(Core.is_ok(Comms.ble_connect(sim, "AA:BB:CC:DD:EE:01")), "ble connect").
Comms.ble_write(sim, "2a37", "0102").
assert(Comms.ble_read(sim, "2a37") == "0102", "ble char write/read").
Comms.ble_disconnect(sim).
print("unit_mqtt_iot_comms_test: PASS").
