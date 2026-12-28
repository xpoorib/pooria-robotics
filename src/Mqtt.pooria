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
use Strings.
use "Core".
use "Hal".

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

type MqttClient { mode as Text, hal as HalDevice, broker_host as Text, broker_port as Int, client_id as Text, keepalive_s as Int, next_packet_id as Int, connected as Bool, tcp_handle as Int, sim_broker as MqttBrokerSim, sim_inbox as List[Any] }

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
  set vh to Binary.concat(vh, Binary.encode_int(Core.clamp_int(keepalive_s, 0, 65535), 2, false, false)).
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

function encode_publish(topic as Text, payload_text as Text, qos as Int, retain as Bool, packet_id as Int) as List[Any]
  if qos < 0 or qos > 1 then
    Core.raise_robotics(Core.ERR_VALIDATION, "MQTT QoS supported: 0 or 1").
  end
  if Strings.contains(topic, "+") or Strings.contains(topic, "#") then
    Core.raise_robotics(Core.ERR_VALIDATION, "PUBLISH topic must not contain wildcards").
  end
  let first as Int be 48 + qos * 2.
  if retain then
    set first to first + 1.
  end
  let body as List[Any] be encode_mqtt_str(topic).
  if qos == 1 then
    set body to Binary.concat(body, Binary.encode_int(packet_id % 65536, 2, false, false)).
  end
  set body to Binary.concat(body, Binary.str_bytes(payload_text)).
  let hdr as List[Any] be [first].
  return Binary.concat(Binary.concat(hdr, encode_remaining_length(len(body))), body).
end

function encode_subscribe(packet_id as Int, topic_filter as Text, qos as Int) as List[Any]
  let body as List[Any] be Binary.encode_int(packet_id % 65536, 2, false, false).
  set body to Binary.concat(body, encode_mqtt_str(topic_filter)).
  Binary.append(body, Core.clamp_int(qos, 0, 1)).
  let hdr as List[Any] be [130].
  return Binary.concat(Binary.concat(hdr, encode_remaining_length(len(body))), body).
end

function encode_puback(packet_id as Int) as List[Any]
  let out as List[Any] be [64, 2].
  return Binary.concat(out, Binary.encode_int(packet_id % 65536, 2, false, false)).
end

function encode_pingreq() as List[Any]
  return [192, 0].
end

function encode_disconnect() as List[Any]
  return [224, 0].
end

# --- MQTT 3.1.1 packet decoder ------------------------------------------
function decode_packet(bytes as List[Any]) as Map[Any, Any]
  if len(bytes) < 2 then
    return Core.err_result(Core.ERR_PROTOCOL, "MQTT packet too short").
  end
  let b0 as Int be Core.require_byte(Conversion.expect_int(bytes[0])).
  let pkt_type as Int be b0 / 16.
  let flags as Int be b0 % 16.
  let rem_res as Map[Any, Any] be decode_remaining_length(bytes, 1).
  if not Core.is_ok(rem_res) then
    return rem_res.
  end
  let rem_info as Map[Any, Any] be Conversion.expect_map(Core.unwrap(rem_res)).
  let rem_len as Int be Conversion.expect_int(rem_info["value"]).
  let start as Int be Conversion.expect_int(rem_info["next"]).
  if len(bytes) < start + rem_len then
    return Core.err_result(Core.ERR_PROTOCOL, "incomplete MQTT packet").
  end
  let total_len as Int be start + rem_len.
  if pkt_type == PKT_CONNACK then
    if rem_len != 2 then
      return Core.err_result(Core.ERR_PROTOCOL, "invalid CONNACK length").
    end
    return Core.ok_result({ "type": PKT_CONNACK, "session_present": Conversion.expect_int(bytes[start]) % 2 == 1, "return_code": Conversion.expect_int(bytes[start + 1]), "consumed": total_len }).
  else if pkt_type == PKT_PUBLISH then
    let qos as Int be flags / 2 % 4.
    let retain as Bool be flags % 2 == 1.
    let tlen as Int be Binary.decode_int(bytes, start, 2, false, false).
    let pos as Int be start + 2.
    if pos + tlen > total_len then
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
      set pos to pos + 2.
    end
    let payload as Text be Binary.bytes_str(Binary.slice(bytes, pos, total_len - pos)).
    return Core.ok_result({ "type": PKT_PUBLISH, "topic": topic, "payload": payload, "qos": qos, "retain": retain, "packet_id": pid, "consumed": total_len }).
  else if pkt_type == PKT_PUBACK then
    return Core.ok_result({ "type": PKT_PUBACK, "packet_id": Binary.decode_int(bytes, start, 2, false, false), "consumed": total_len }).
  else if pkt_type == PKT_SUBACK then
    let pid as Int be Binary.decode_int(bytes, start, 2, false, false).
    let granted as List[Any] be Binary.slice(bytes, start + 2, rem_len - 2).
    return Core.ok_result({ "type": PKT_SUBACK, "packet_id": pid, "granted": granted, "consumed": total_len }).
  else if pkt_type == PKT_PINGRESP then
    return Core.ok_result({ "type": PKT_PINGRESP, "consumed": total_len }).
  end
  return Core.ok_result({ "type": pkt_type, "flags": flags, "consumed": total_len }).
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
  return MqttClient { mode: "sim", hal: Hal.new_sim(Hal.profile_sim_generic()), broker_host: "sim://local", broker_port: 1883, client_id: client_id, keepalive_s: 60, next_packet_id: 1, connected: false, tcp_handle: -1, sim_broker: broker, sim_inbox: [] }.
end

function new_bridge_client(hal as HalDevice, host as Text, port as Int, client_id as Text, keepalive_s as Int) as MqttClient
  if Hal.is_sim(hal) then
    Core.raise_robotics(Core.ERR_CONFIG, "bridge MQTT client requires a connected pooria-hw-bridge HAL").
  end
  return MqttClient { mode: "bridge", hal: hal, broker_host: host, broker_port: port, client_id: client_id, keepalive_s: keepalive_s, next_packet_id: 1, connected: false, tcp_handle: -1, sim_broker: new_sim_broker(), sim_inbox: [] }.
end

function bridge_send_bytes(c as MqttClient, pkt as List[Any]) as Void
  Hal.rpc_call(c.hal, "tcp.send_hex", { "handle": c.tcp_handle, "hex": Binary.to_hex(pkt) }).
end

function bridge_recv_bytes(c as MqttClient, max_bytes as Int, timeout_ms as Int) as List[Any]
  let hex as Text be Conversion.expect_text(Hal.rpc_call(c.hal, "tcp.recv_hex", { "handle": c.tcp_handle, "max_bytes": max_bytes, "timeout_ms": timeout_ms })).
  if hex == "" then
    return [].
  end
  return Binary.from_hex(hex).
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
end

function connect(c as MqttClient, username as Text, password as Text) as Map[Any, Any]
  if c.mode == "sim" then
    set c.connected to true.
    return Core.ok_result({ "return_code": 0, "broker": c.broker_host }).
  end
  let h as Int be Conversion.expect_int(Hal.rpc_call(c.hal, "tcp.open", { "host": c.broker_host, "port": c.broker_port, "timeout_ms": c.hal.timeout_ms })).
  set c.tcp_handle to h.
  bridge_send_bytes(c, encode_connect(c.client_id, c.keepalive_s, true, username, password)).
  let raw as List[Any] be bridge_recv_bytes(c, 64, c.hal.timeout_ms).
  let dec as Map[Any, Any] be decode_packet(raw).
  if not Core.is_ok(dec) then
    disconnect(c).
    return dec.
  end
  let info as Map[Any, Any] be Conversion.expect_map(Core.unwrap(dec)).
  if Conversion.expect_int(info["type"]) != PKT_CONNACK then
    disconnect(c).
    return Core.err_result(Core.ERR_PROTOCOL, "expected CONNACK").
  end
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
        Collections.push(c.sim_inbox, { "topic": rt, "payload": c.sim_broker.retained[rk], "retain": true }).
      end
    end
    return Core.ok_result({ "packet_id": pid, "granted": [qos] }).
  end
  bridge_send_bytes(c, encode_subscribe(pid, topic_filter, qos)).
  let raw as List[Any] be bridge_recv_bytes(c, 64, c.hal.timeout_ms).
  let dec as Map[Any, Any] be decode_packet(raw).
  if not Core.is_ok(dec) then
    return dec.
  end
  return Core.ok_result(Core.unwrap(dec)).
end

function publish(c as MqttClient, topic as Text, payload as Text, qos as Int, retain as Bool) as Map[Any, Any]
  if not c.connected then
    return Core.err_result(Core.ERR_DISCONNECTED, "MQTT client not connected").
  end
  let pid as Int be c.next_packet_id.
  set c.next_packet_id to pid % 65535 + 1.
  if c.mode == "sim" then
    let pkt as List[Any] be encode_publish(topic, payload, qos, retain, pid).
    # Validate round-trip wire encoding even in simulation mode.
    let dec as Map[Any, Any] be decode_packet(pkt).
    if not Core.is_ok(dec) then
      return dec.
    end
    if retain then
      set c.sim_broker.retained[topic] to payload.
    end
    Collections.push(c.sim_broker.inbox, { "topic": topic, "payload": payload, "qos": qos, "retain": retain }).
    let filters as List[Any] be Collections.keys(c.sim_broker.subs).
    for f in filters do
      let ft as Text be Conversion.expect_text(f).
      if topic_matches(ft, topic) then
        let q as List[Any] be Conversion.expect_list(c.sim_broker.subs[f]).
        Collections.push(q, { "topic": topic, "payload": payload, "qos": qos, "retain": retain }).
      end
    end
    return Core.ok_result({ "packet_id": pid, "bytes": len(pkt) }).
  end
  let pkt as List[Any] be encode_publish(topic, payload, qos, retain, pid).
  bridge_send_bytes(c, pkt).
  if qos == 1 then
    let raw as List[Any] be bridge_recv_bytes(c, 32, c.hal.timeout_ms).
    let dec as Map[Any, Any] be decode_packet(raw).
    if not Core.is_ok(dec) then
      return dec.
    end
  end
  return Core.ok_result({ "packet_id": pid, "bytes": len(pkt) }).
end

function ping(c as MqttClient) as Bool
  if not c.connected then
    return false.
  end
  if c.mode == "sim" then
    return true.
  end
  bridge_send_bytes(c, encode_pingreq()).
  let raw as List[Any] be bridge_recv_bytes(c, 16, c.hal.timeout_ms).
  let dec as Map[Any, Any] be decode_packet(raw).
  if not Core.is_ok(dec) then
    return false.
  end
  let info as Map[Any, Any] be Conversion.expect_map(Core.unwrap(dec)).
  return Conversion.expect_int(info["type"]) == PKT_PINGRESP.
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
  let raw as List[Any] be bridge_recv_bytes(c, 4096, timeout_ms).
  if len(raw) == 0 then
    return Core.err_result(Core.ERR_TIMEOUT, "no message").
  end
  return decode_packet(raw).
end
