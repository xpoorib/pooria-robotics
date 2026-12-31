# MQTT 3.1.1 protocol codec + client transport.
# Supports:
#   - Byte-exact MQTT 3.1.1 wire encoding & decoding (CONNECT, CONNACK,
#     PUBLISH QoS 0/1, PUBACK, SUBSCRIBE, SUBACK, PINGREQ, PINGRESP, DISCONNECT)
#   - Topic wildcard matching (+ and #)
#   - In-memory loopback broker for hardware-independent simulation
#   - Real TCP broker transport via pooria-hw-bridge raw-hex TCP relay
#     (avoids stock POORIA's UTF-8 restriction on raw binary TCP buffers)
use Binary.
use Collections.
use Conversion.
use Math.
use Strings.
use Time.
use "Core.por".
use "Hal.por".

fix PKT_CONNECT be 1.
fix PKT_CONNACK be 2.
fix PKT_PUBLISH be 3.
fix PKT_PUBACK be 4.
fix PKT_SUBSCRIBE be 8.
fix PKT_SUBACK be 9.
fix PKT_PINGREQ be 12.
fix PKT_PINGRESP be 13.
fix PKT_DISCONNECT be 14.

type MqttBrokerSim { subs as Map[Any, Any], retained as Map[Any, Any], inbox as List[Any] }

type MqttClient { mode as Text, hal as HalDevice, broker_host as Text, broker_port as Int, client_id as Text, keepalive_s as Int, next_packet_id as Int, connected as Bool, tcp_handle as Int, sim_broker as MqttBrokerSim, sim_inbox as List[Any], rx_buffer as List[Any], pending_messages as List[Any] }

# --- MQTT varint & string primitives ------------------------------------
function encode_remaining_length(length as Int) as List[Any]
  if length < 0 or length > 268435455 then
    Core.raise_robotics(Core.ERR_PROTOCOL, "MQTT remaining length out of range").
  end
  let out as List[Any] be [].
  let x as Int be length.
  while true do
    let enc as Int be x % 128.
    set x to x / 128.
    if x > 0 then
      set enc to enc + 128.
    end
    Binary.append(out, enc).
    if x == 0 then
      return out.
    end
  end
  return out.
end

# Returns ok_result({"value": Int, "next": Int}) or err_result.
function decode_remaining_length(bytes as List[Any], offset as Int) as Map[Any, Any]
  let mult as Int be 1.
  let val as Int be 0.
  let i as Int be offset.
  let count as Int be 0.
  while i < len(bytes) do
    let b as Int be Core.require_byte(Conversion.expect_int(bytes[i])).
    set val to val + b % 128 * mult.
    set i to i + 1.
    set count to count + 1.
    if b < 128 then
      return Core.ok_result({ "value": val, "next": i }).
    end
    if count >= 4 then
      return Core.err_result(Core.ERR_PROTOCOL, "malformed MQTT remaining length (>4 bytes)").
    end
    set mult to mult * 128.
  end
  return Core.err_result(Core.ERR_PROTOCOL, "truncated MQTT remaining length").
end

function encode_mqtt_str(s as Text) as List[Any]
  let raw as List[Any] be Binary.str_bytes(s).
  let n as Int be len(raw).
  if n > 65535 then
    Core.raise_robotics(Core.ERR_PROTOCOL, "MQTT string exceeds 65535 bytes").
  end
  return Binary.concat(Binary.encode_int(n, 2, false, false), raw).
end

# --- MQTT 3.1.1 packet encoders -----------------------------------------
function encode_connect(client_id as Text, keepalive_s as Int, clean_session as Bool, username as Text, password as Text) as List[Any]
  if keepalive_s < 0 or keepalive_s > 65535 then
    Core.raise_robotics(Core.ERR_VALIDATION, "MQTT keepalive_s must be 0..65535").
  end
  if password != "" and username == "" then
    Core.raise_robotics(Core.ERR_VALIDATION, "MQTT password requires a username").
  end
  let flags as Int be 0.
  if clean_session then
    set flags to flags + 2.
  end
  if username != "" then
    set flags to flags + 128.
  end
  if password != "" then
    set flags to flags + 64.
  end
  # Protocol Name "MQTT", Protocol Level 4 (3.1.1)
  let vh as List[Any] be encode_mqtt_str("MQTT").
  Binary.append(vh, 4).
  Binary.append(vh, flags).
  set vh to Binary.concat(vh, Binary.encode_int(keepalive_s, 2, false, false)).
  let payload as List[Any] be encode_mqtt_str(client_id).
  if username != "" then
    set payload to Binary.concat(payload, encode_mqtt_str(username)).
  end
  if password != "" then
    set payload to Binary.concat(payload, encode_mqtt_str(password)).
  end
  let body as List[Any] be Binary.concat(vh, payload).
  let hdr as List[Any] be [16].
  return Binary.concat(Binary.concat(hdr, encode_remaining_length(len(body))), body).
end

function encode_publish_bytes(topic as Text, payload_bytes as List[Any], qos as Int, retain as Bool, packet_id as Int) as List[Any]
  if qos < 0 or qos > 1 then
    Core.raise_robotics(Core.ERR_VALIDATION, "MQTT QoS supported: 0 or 1").
  end
  if topic == "" or Strings.contains(topic, "+") or Strings.contains(topic, "#") then
    Core.raise_robotics(Core.ERR_VALIDATION, "PUBLISH topic must be non-empty and must not contain wildcards").
  end
  for b in payload_bytes do
    Core.require_byte(Conversion.expect_int(b)).
  end
  let first as Int be 48 + qos * 2.
  if retain then
    set first to first + 1.
  end
  let body as List[Any] be encode_mqtt_str(topic).
  if qos == 1 then
    if packet_id < 1 or packet_id > 65535 then
      Core.raise_robotics(Core.ERR_VALIDATION, "QoS 1 PUBLISH packet_id must be 1..65535").
    end
    set body to Binary.concat(body, Binary.encode_int(packet_id, 2, false, false)).
  end
  set body to Binary.concat(body, payload_bytes).
  let hdr as List[Any] be [first].
  return Binary.concat(Binary.concat(hdr, encode_remaining_length(len(body))), body).
end

function encode_publish(topic as Text, payload_text as Text, qos as Int, retain as Bool, packet_id as Int) as List[Any]
  return encode_publish_bytes(topic, Binary.str_bytes(payload_text), qos, retain, packet_id).
end

function encode_subscribe(packet_id as Int, topic_filter as Text, qos as Int) as List[Any]
  if packet_id < 1 or packet_id > 65535 then
    Core.raise_robotics(Core.ERR_VALIDATION, "SUBSCRIBE packet_id must be 1..65535").
  end
  if qos < 0 or qos > 1 then
    Core.raise_robotics(Core.ERR_VALIDATION, "MQTT subscription QoS supported: 0 or 1").
  end
  if topic_filter == "" then
    Core.raise_robotics(Core.ERR_VALIDATION, "MQTT topic filter must not be empty").
  end
  let body as List[Any] be Binary.encode_int(packet_id, 2, false, false).
  set body to Binary.concat(body, encode_mqtt_str(topic_filter)).
  Binary.append(body, Core.clamp_int(qos, 0, 1)).
  let hdr as List[Any] be [130].
  return Binary.concat(Binary.concat(hdr, encode_remaining_length(len(body))), body).
end

function encode_puback(packet_id as Int) as List[Any]
  if packet_id < 1 or packet_id > 65535 then
    Core.raise_robotics(Core.ERR_VALIDATION, "PUBACK packet_id must be 1..65535").
  end
  let out as List[Any] be [64, 2].
  return Binary.concat(out, Binary.encode_int(packet_id, 2, false, false)).
end

function encode_pingreq() as List[Any]
  return [192, 0].
end

function encode_disconnect() as List[Any]
  return [224, 0].
end

# Build the public payload representation shared by decoded and simulated
# messages. Binary data is never lossy-converted to text.
function payload_fields(payload_bytes as List[Any]) as Map[Any, Any]
  let payload_hex as Text be Binary.to_hex(payload_bytes).
  let payload_utf8 as Bool be true.
  let payload as Text be "".
  attempt
    set payload to Binary.bytes_str(payload_bytes).
  rescue e as Error
    set payload_utf8 to false.
  end
  let payload_value as Any be nil.
  if payload_utf8 then
    set payload_value to payload.
  end
  return { "payload": payload_value, "payload_utf8": payload_utf8, "payload_hex": payload_hex, "payload_bytes": Binary.copy(payload_bytes) }.
end

# --- MQTT 3.1.1 packet decoder ------------------------------------------
# decode_packet accepts exactly one complete packet. TCP users must use
# decode_stream_packet so trailing bytes are retained for the next packet.
function decode_packet(bytes as List[Any]) as Map[Any, Any]
  if len(bytes) < 2 then
    return Core.err_result(Core.ERR_PROTOCOL, "MQTT packet too short").
  end
  let b0 as Int be Core.require_byte(Conversion.expect_int(bytes[0])).
  let pkt_type as Int be b0 / 16.
  let flags as Int be b0 % 16.
  if pkt_type == 0 or pkt_type == 15 then
    return Core.err_result(Core.ERR_PROTOCOL, "invalid MQTT packet type").
  end
  if pkt_type != PKT_PUBLISH and pkt_type != PKT_SUBSCRIBE and flags != 0 then
    return Core.err_result(Core.ERR_PROTOCOL, "invalid MQTT fixed-header flags").
  end
  if pkt_type == PKT_SUBSCRIBE and flags != 2 then
    return Core.err_result(Core.ERR_PROTOCOL, "SUBSCRIBE flags must be 0x2").
  end
  let rem_res as Map[Any, Any] be decode_remaining_length(bytes, 1).
  if not Core.is_ok(rem_res) then
    return rem_res.
  end
  let rem_info as Map[Any, Any] be Conversion.expect_map(Core.unwrap(rem_res)).
  let rem_len as Int be Conversion.expect_int(rem_info["value"]).
  let start as Int be Conversion.expect_int(rem_info["next"]).
  let total_len as Int be start + rem_len.
  if len(bytes) < total_len then
    return Core.err_result(Core.ERR_PROTOCOL, "incomplete MQTT packet").
  end
  if len(bytes) > total_len then
    return Core.err_result(Core.ERR_PROTOCOL, "trailing bytes after MQTT packet").
  end
  if pkt_type == PKT_CONNACK then
    if rem_len != 2 then
      return Core.err_result(Core.ERR_PROTOCOL, "invalid CONNACK length").
    end
    let session_flag as Int be Core.require_byte(Conversion.expect_int(bytes[start])).
    let return_code as Int be Core.require_byte(Conversion.expect_int(bytes[start + 1])).
    if session_flag > 1 or return_code > 5 then
      return Core.err_result(Core.ERR_PROTOCOL, "invalid CONNACK flags or return code").
    end
    return Core.ok_result({ "type": PKT_CONNACK, "session_present": session_flag == 1, "return_code": return_code, "consumed": total_len }).
  else if pkt_type == PKT_PUBLISH then
    let qos as Int be flags / 2 % 4.
    if qos == 3 then
      return Core.err_result(Core.ERR_PROTOCOL, "MQTT PUBLISH QoS 3 is invalid").
    end
    let retain as Bool be flags % 2 == 1.
    if rem_len < 2 then
      return Core.err_result(Core.ERR_PROTOCOL, "PUBLISH missing topic length").
    end
    let tlen as Int be Binary.decode_int(bytes, start, 2, false, false).
    let pos as Int be start + 2.
    if tlen == 0 or pos + tlen > total_len then
      return Core.err_result(Core.ERR_PROTOCOL, "invalid PUBLISH topic length").
    end
    let topic as Text be Binary.bytes_str(Binary.slice(bytes, pos, tlen)).
    set pos to pos + tlen.
    let pid as Int be 0.
    if qos > 0 then
      if pos + 2 > total_len then
        return Core.err_result(Core.ERR_PROTOCOL, "missing PUBLISH packet_id").
      end
      set pid to Binary.decode_int(bytes, pos, 2, false, false).
      if pid == 0 then
        return Core.err_result(Core.ERR_PROTOCOL, "PUBLISH packet_id must be non-zero").
      end
      set pos to pos + 2.
    end
    let payload_bytes as List[Any] be Binary.slice(bytes, pos, total_len - pos).
    let fields as Map[Any, Any] be payload_fields(payload_bytes).
    set fields["type"] to PKT_PUBLISH.
    set fields["topic"] to topic.
    set fields["qos"] to qos.
    set fields["retain"] to retain.
    set fields["packet_id"] to pid.
    set fields["consumed"] to total_len.
    return Core.ok_result(fields).
  else if pkt_type == PKT_PUBACK then
    if rem_len != 2 then
      return Core.err_result(Core.ERR_PROTOCOL, "invalid PUBACK length").
    end
    let pid as Int be Binary.decode_int(bytes, start, 2, false, false).
    if pid == 0 then
      return Core.err_result(Core.ERR_PROTOCOL, "PUBACK packet_id must be non-zero").
    end
    return Core.ok_result({ "type": PKT_PUBACK, "packet_id": pid, "consumed": total_len }).
  else if pkt_type == PKT_SUBACK then
    if rem_len < 3 then
      return Core.err_result(Core.ERR_PROTOCOL, "invalid SUBACK length").
    end
    let pid as Int be Binary.decode_int(bytes, start, 2, false, false).
    if pid == 0 then
      return Core.err_result(Core.ERR_PROTOCOL, "SUBACK packet_id must be non-zero").
    end
    let granted as List[Any] be Binary.slice(bytes, start + 2, rem_len - 2).
    for code in granted do
      let granted_code as Int be Core.require_byte(Conversion.expect_int(code)).
      if granted_code != 0 and granted_code != 1 and granted_code != 2 and granted_code != 128 then
        return Core.err_result(Core.ERR_PROTOCOL, "invalid SUBACK return code").
      end
    end
    return Core.ok_result({ "type": PKT_SUBACK, "packet_id": pid, "granted": granted, "consumed": total_len }).
  else if pkt_type == PKT_PINGRESP then
    if rem_len != 0 then
      return Core.err_result(Core.ERR_PROTOCOL, "invalid PINGRESP length").
    end
    return Core.ok_result({ "type": PKT_PINGRESP, "consumed": total_len }).
  else if pkt_type == PKT_DISCONNECT then
    if rem_len != 0 then
      return Core.err_result(Core.ERR_PROTOCOL, "invalid DISCONNECT length").
    end
  end
  return Core.ok_result({ "type": pkt_type, "flags": flags, "consumed": total_len }).
end

# Decode one packet from a possibly fragmented/coalesced TCP byte stream.
# Incomplete input is an ok result with complete=false and the original bytes;
# malformed input is an err_result and must not be silently discarded.
function decode_stream_packet(bytes as List[Any]) as Map[Any, Any]
  if len(bytes) == 0 then
    return Core.ok_result({ "complete": false, "remaining": [] }).
  end
  if len(bytes) < 2 then
    return Core.ok_result({ "complete": false, "remaining": Binary.copy(bytes) }).
  end
  let rem_res as Map[Any, Any] be decode_remaining_length(bytes, 1).
  if not Core.is_ok(rem_res) then
    let message as Text be Conversion.expect_text(rem_res["message"]).
    if Strings.contains(message, "truncated") then
      return Core.ok_result({ "complete": false, "remaining": Binary.copy(bytes) }).
    end
    return rem_res.
  end
  let rem_info as Map[Any, Any] be Conversion.expect_map(Core.unwrap(rem_res)).
  let rem_len as Int be Conversion.expect_int(rem_info["value"]).
  let start as Int be Conversion.expect_int(rem_info["next"]).
  let total_len as Int be start + rem_len.
  if len(bytes) < total_len then
    return Core.ok_result({ "complete": false, "remaining": Binary.copy(bytes) }).
  end
  let one_packet as List[Any] be Binary.slice(bytes, 0, total_len).
  let dec as Map[Any, Any] be decode_packet(one_packet).
  if not Core.is_ok(dec) then
    return dec.
  end
  return Core.ok_result({ "complete": true, "packet": Core.unwrap(dec), "remaining": Binary.slice(bytes, total_len, len(bytes) - total_len) }).
end

# --- Topic wildcard matcher (+ and #) -----------------------------------
function topic_matches(filter as Text, topic as Text) as Bool
  if filter == "#" then
    return true.
  end
  let fp as List[Any] be Strings.split(filter, "/").
  let tp as List[Any] be Strings.split(topic, "/").
  let i as Int be 0.
  while i < len(fp) do
    let f as Text be Conversion.expect_text(fp[i]).
    if f == "#" then
      return true.
    end
    if i >= len(tp) then
      return false.
    end
    let t as Text be Conversion.expect_text(tp[i]).
    if f != "+" and f != t then
      return false.
    end
    set i to i + 1.
  end
  return i == len(tp).
end

# --- Simulated broker ---------------------------------------------------
function new_sim_broker() as MqttBrokerSim
  return MqttBrokerSim { subs: {}, retained: {}, inbox: [] }.
end

function new_sim_client(client_id as Text, broker as MqttBrokerSim) as MqttClient
  return MqttClient { mode: "sim", hal: Hal.new_sim(Hal.profile_sim_generic()), broker_host: "sim://local", broker_port: 1883, client_id: client_id, keepalive_s: 60, next_packet_id: 1, connected: false, tcp_handle: -1, sim_broker: broker, sim_inbox: [], rx_buffer: [], pending_messages: [] }.
end

function new_bridge_client(hal as HalDevice, host as Text, port as Int, client_id as Text, keepalive_s as Int) as MqttClient
  if Hal.is_sim(hal) then
    Core.raise_robotics(Core.ERR_CONFIG, "bridge MQTT client requires a connected pooria-hw-bridge HAL").
  end
  if not hal.connected then
    Core.raise_robotics(Core.ERR_DISCONNECTED, "bridge MQTT client requires a connected HAL").
  end
  Hal.require_capability(hal, "tcp").
  return MqttClient { mode: "bridge", hal: hal, broker_host: host, broker_port: port, client_id: client_id, keepalive_s: keepalive_s, next_packet_id: 1, connected: false, tcp_handle: -1, sim_broker: new_sim_broker(), sim_inbox: [], rx_buffer: [], pending_messages: [] }.
end

# Close only the MQTT relay, leaving the owning HAL available for other users.
# This is used after a synchronous protocol failure where a late packet could
# otherwise be consumed as the response to a later request.
function invalidate_mqtt_bridge(c as MqttClient, message as Text) as Void
  if c.mode == "bridge" and c.tcp_handle > 0 then
    attempt
      Hal.rpc_call(c.hal, "tcp.close", { "handle": c.tcp_handle }).
    # The original protocol/disconnection error is more useful.
    rescue e as Error
    end
    set c.tcp_handle to -1.
  end
  set c.connected to false.
  set c.rx_buffer to [].
  set c.pending_messages to [].
  set c.hal.last_error to message.
end

function bridge_send_bytes(c as MqttClient, pkt as List[Any]) as Void
  let sent as Int be -1.
  attempt
    set sent to Conversion.expect_int(Hal.rpc_call(c.hal, "tcp.send_hex", { "handle": c.tcp_handle, "hex": Binary.to_hex(pkt) })).
  rescue e as Error
    let message as Text be e.message.
    invalidate_mqtt_bridge(c, message).
    Core.raise_robotics(Core.ERR_DISCONNECTED, "MQTT TCP write failed: " + message).
  end
  if sent != len(pkt) then
    let message as Text be "incomplete MQTT TCP write".
    invalidate_mqtt_bridge(c, message).
    Core.raise_robotics(Core.ERR_DISCONNECTED, message).
  end
end

function bridge_recv_bytes(c as MqttClient, max_bytes as Int, timeout_ms as Int) as List[Any]
  if max_bytes < 1 or max_bytes > 16384 then
    Core.raise_robotics(Core.ERR_VALIDATION, "MQTT TCP read size must be 1..16384").
  end
  let hex as Text be "".
  attempt
    set hex to Conversion.expect_text(Hal.rpc_call(c.hal, "tcp.recv_hex", { "handle": c.tcp_handle, "max_bytes": max_bytes, "timeout_ms": timeout_ms })).
  rescue e as Error
    let message as Text be e.message.
    invalidate_mqtt_bridge(c, message).
    Core.raise_robotics(Core.ERR_DISCONNECTED, "MQTT TCP read failed: " + message).
  end
  if hex == "" then
    return [].
  end
  let raw as List[Any] be [].
  attempt
    set raw to Binary.from_hex(hex).
  rescue e as Error
    let message as Text be "invalid hex from MQTT TCP relay: " + e.message.
    invalidate_mqtt_bridge(c, message).
    Core.raise_robotics(Core.ERR_PROTOCOL, message).
  end
  return raw.
end

# Receive exactly one MQTT packet, retaining partial and trailing bytes in the
# client. The timeout uses the monotonic clock and does not discard a partial
# packet when more time is needed.
function bridge_receive_packet(c as MqttClient, timeout_ms as Int) as Map[Any, Any]
  if timeout_ms < 0 then
    return Core.err_result(Core.ERR_VALIDATION, "MQTT receive timeout must be >= 0").
  end
  let started as Num be Time.clock().
  while true do
    if len(c.rx_buffer) > 0 then
      let decoded as Map[Any, Any] be {}.
      attempt
        set decoded to decode_stream_packet(c.rx_buffer).
      rescue e as Error
        set c.rx_buffer to [].
        Core.raise_robotics(Core.ERR_PROTOCOL, "invalid MQTT stream packet: " + e.message).
      end
      if not Core.is_ok(decoded) then
        set c.rx_buffer to [].
        return decoded.
      end
      let info as Map[Any, Any] be Conversion.expect_map(Core.unwrap(decoded)).
      if Conversion.expect_bool(info["complete"]) then
        set c.rx_buffer to Conversion.expect_list(info["remaining"]).
        return Core.ok_result(info["packet"]).
      end
    end
    let elapsed_ms as Int be Math.round((Time.clock() - started) * 1000.0).
    if elapsed_ms >= timeout_ms then
      return Core.err_result(Core.ERR_TIMEOUT, "timed out waiting for MQTT packet").
    end
    let raw as List[Any] be bridge_recv_bytes(c, 4096, timeout_ms - elapsed_ms).
    if len(raw) == 0 then
      return Core.err_result(Core.ERR_TIMEOUT, "timed out waiting for MQTT packet").
    end
    set c.rx_buffer to Binary.concat(c.rx_buffer, raw).
    if len(c.rx_buffer) > 1048576 then
      set c.rx_buffer to [].
      return Core.err_result(Core.ERR_LIMIT, "MQTT stream buffer exceeded 1 MiB").
    end
  end
  return Core.err_result(Core.ERR_PROTOCOL, "unreachable MQTT receive state").
end

# Wait for a synchronous response while preserving asynchronous PUBLISH
# messages for poll_message. A mismatched acknowledgement is a protocol error,
# never a successful response for the current request.
function bridge_wait_for_packet(c as MqttClient, expected_type as Int, packet_id as Int, timeout_ms as Int) as Map[Any, Any]
  if timeout_ms < 0 then
    return Core.err_result(Core.ERR_VALIDATION, "MQTT receive timeout must be >= 0").
  end
  let started as Num be Time.clock().
  while true do
    let elapsed_ms as Int be Math.round((Time.clock() - started) * 1000.0).
    if elapsed_ms >= timeout_ms then
      let message as Text be "timed out waiting for MQTT response".
      invalidate_mqtt_bridge(c, message).
      return Core.err_result(Core.ERR_TIMEOUT, message).
    end
    let received as Map[Any, Any] be {}.
    attempt
      set received to bridge_receive_packet(c, timeout_ms - elapsed_ms).
    rescue e as Error
      let message as Text be e.message.
      invalidate_mqtt_bridge(c, message).
      return Core.err_result(Core.ERR_PROTOCOL, message).
    end
    if not Core.is_ok(received) then
      let message as Text be Conversion.expect_text(received["message"]).
      invalidate_mqtt_bridge(c, message).
      return received.
    end
    let pkt as Map[Any, Any] be Conversion.expect_map(Core.unwrap(received)).
    let pkt_type as Int be Conversion.expect_int(pkt["type"]).
    if pkt_type == PKT_PUBLISH then
      Collections.push(c.pending_messages, pkt).
      continue.
    end
    if pkt_type != expected_type then
      let message as Text be "expected MQTT packet type " + to_text(expected_type) + ", received " + to_text(pkt_type).
      invalidate_mqtt_bridge(c, message).
      return Core.err_result(Core.ERR_PROTOCOL, message).
    end
    if expected_type == PKT_PUBACK or expected_type == PKT_SUBACK then
      if Conversion.expect_int(pkt["packet_id"]) != packet_id then
        let message as Text be "MQTT acknowledgement packet_id mismatch".
        invalidate_mqtt_bridge(c, message).
        return Core.err_result(Core.ERR_PROTOCOL, message).
      end
    end
    return Core.ok_result(pkt).
  end
  return Core.err_result(Core.ERR_PROTOCOL, "unreachable MQTT response state").
end

function disconnect(c as MqttClient) as Void
  if c.mode == "bridge" and c.tcp_handle > 0 then
    attempt
      bridge_send_bytes(c, encode_disconnect()).
    rescue e as Error
      let ignored as Text be e.message.
    end
    attempt
      Hal.rpc_call(c.hal, "tcp.close", { "handle": c.tcp_handle }).
    rescue e as Error
      let ignored as Text be e.message.
    end
    set c.tcp_handle to -1.
  end
  set c.connected to false.
  set c.rx_buffer to [].
  set c.pending_messages to [].
end

function connect(c as MqttClient, username as Text, password as Text) as Map[Any, Any]
  if c.mode == "sim" then
    set c.connected to true.
    return Core.ok_result({ "return_code": 0, "broker": c.broker_host }).
  end
  let h as Int be Conversion.expect_int(Hal.rpc_call(c.hal, "tcp.open", { "host": c.broker_host, "port": c.broker_port, "timeout_ms": c.hal.timeout_ms })).
  set c.tcp_handle to h.
  bridge_send_bytes(c, encode_connect(c.client_id, c.keepalive_s, true, username, password)).
  let dec as Map[Any, Any] be bridge_wait_for_packet(c, PKT_CONNACK, 0, c.hal.timeout_ms).
  if not Core.is_ok(dec) then
    disconnect(c).
    return dec.
  end
  let info as Map[Any, Any] be Conversion.expect_map(Core.unwrap(dec)).
  let rc as Int be Conversion.expect_int(info["return_code"]).
  if rc != 0 then
    disconnect(c).
    return Core.err_result(Core.ERR_PROTOCOL, "MQTT CONNACK rejected with code " + to_text(rc)).
  end
  set c.connected to true.
  return Core.ok_result({ "return_code": rc, "broker": c.broker_host }).
end

function subscribe(c as MqttClient, topic_filter as Text, qos as Int) as Map[Any, Any]
  if not c.connected then
    return Core.err_result(Core.ERR_DISCONNECTED, "MQTT client not connected").
  end
  let pid as Int be c.next_packet_id.
  set c.next_packet_id to pid % 65535 + 1.
  if c.mode == "sim" then
    set c.sim_broker.subs[topic_filter] to c.sim_inbox.
    # Deliver matching retained messages immediately.
    let rkeys as List[Any] be Collections.keys(c.sim_broker.retained).
    for rk in rkeys do
      let rt as Text be Conversion.expect_text(rk).
      if topic_matches(topic_filter, rt) then
        let retained_bytes as List[Any] be Conversion.expect_list(c.sim_broker.retained[rk]).
        let retained_msg as Map[Any, Any] be payload_fields(retained_bytes).
        set retained_msg["topic"] to rt.
        set retained_msg["qos"] to 0.
        set retained_msg["retain"] to true.
        Collections.push(c.sim_inbox, retained_msg).
      end
    end
    return Core.ok_result({ "packet_id": pid, "granted": [qos] }).
  end
  bridge_send_bytes(c, encode_subscribe(pid, topic_filter, qos)).
  let dec as Map[Any, Any] be bridge_wait_for_packet(c, PKT_SUBACK, pid, c.hal.timeout_ms).
  if not Core.is_ok(dec) then
    return dec.
  end
  let info as Map[Any, Any] be Conversion.expect_map(Core.unwrap(dec)).
  let granted as List[Any] be Conversion.expect_list(info["granted"]).
  if len(granted) != 1 then
    return Core.err_result(Core.ERR_PROTOCOL, "SUBACK must grant exactly one topic filter").
  end
  if Conversion.expect_int(granted[0]) == 128 then
    return Core.err_result(Core.ERR_HARDWARE, "MQTT broker rejected subscription").
  end
  return Core.ok_result({ "packet_id": pid, "granted": granted }).
end

# Publish arbitrary MQTT payload bytes. Text callers should use publish(),
# which delegates to this function after UTF-8 encoding.
function publish_bytes(c as MqttClient, topic as Text, payload_bytes as List[Any], qos as Int, retain as Bool) as Map[Any, Any]
  if not c.connected then
    return Core.err_result(Core.ERR_DISCONNECTED, "MQTT client not connected").
  end
  let pid as Int be c.next_packet_id.
  set c.next_packet_id to pid % 65535 + 1.
  let pkt as List[Any] be encode_publish_bytes(topic, payload_bytes, qos, retain, pid).
  if c.mode == "sim" then
    # Validate round-trip wire encoding even in simulation mode.
    let dec as Map[Any, Any] be decode_packet(pkt).
    if not Core.is_ok(dec) then
      return dec.
    end
    let message as Map[Any, Any] be payload_fields(payload_bytes).
    set message["topic"] to topic.
    set message["qos"] to qos.
    set message["retain"] to retain.
    if retain then
      set c.sim_broker.retained[topic] to Binary.copy(payload_bytes).
    end
    Collections.push(c.sim_broker.inbox, message).
    let filters as List[Any] be Collections.keys(c.sim_broker.subs).
    for f in filters do
      let ft as Text be Conversion.expect_text(f).
      if topic_matches(ft, topic) then
        let q as List[Any] be Conversion.expect_list(c.sim_broker.subs[f]).
        Collections.push(q, message).
      end
    end
    return Core.ok_result({ "packet_id": pid, "bytes": len(pkt) }).
  end
  bridge_send_bytes(c, pkt).
  if qos == 1 then
    let dec as Map[Any, Any] be bridge_wait_for_packet(c, PKT_PUBACK, pid, c.hal.timeout_ms).
    if not Core.is_ok(dec) then
      return dec.
    end
  end
  return Core.ok_result({ "packet_id": pid, "bytes": len(pkt) }).
end

function publish(c as MqttClient, topic as Text, payload as Text, qos as Int, retain as Bool) as Map[Any, Any]
  return publish_bytes(c, topic, Binary.str_bytes(payload), qos, retain).
end

function ping(c as MqttClient) as Bool
  if not c.connected then
    return false.
  end
  if c.mode == "sim" then
    return true.
  end
  bridge_send_bytes(c, encode_pingreq()).
  let dec as Map[Any, Any] be bridge_wait_for_packet(c, PKT_PINGRESP, 0, c.hal.timeout_ms).
  if not Core.is_ok(dec) then
    return false.
  end
  return true.
end

function poll_message(c as MqttClient, timeout_ms as Int) as Map[Any, Any]
  if not c.connected then
    return Core.err_result(Core.ERR_DISCONNECTED, "MQTT client not connected").
  end
  if c.mode == "sim" then
    if len(c.sim_inbox) == 0 then
      return Core.err_result(Core.ERR_TIMEOUT, "no message").
    end
    let msg as Any be Collections.remove_at(c.sim_inbox, 0).
    return Core.ok_result(msg).
  end
  if len(c.pending_messages) > 0 then
    let queued as Any be Collections.remove_at(c.pending_messages, 0).
    return Core.ok_result(queued).
  end
  let received as Map[Any, Any] be bridge_receive_packet(c, timeout_ms).
  if not Core.is_ok(received) then
    return received.
  end
  let pkt as Map[Any, Any] be Conversion.expect_map(Core.unwrap(received)).
  if Conversion.expect_int(pkt["type"]) != PKT_PUBLISH then
    return Core.err_result(Core.ERR_PROTOCOL, "expected asynchronous MQTT PUBLISH").
  end
  if Conversion.expect_int(pkt["qos"]) == 1 then
    bridge_send_bytes(c, encode_puback(Conversion.expect_int(pkt["packet_id"]))).
  end
  return Core.ok_result(pkt).
end
