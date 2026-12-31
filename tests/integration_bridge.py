#!/usr/bin/env python3
"""
End-to-end integration tests for POORIA Robotics:
  1. POORIA example 05 talking to live `pooria-hw-bridge --sim` over TCP.
  2. Real POSIX PTY pair testing real `termios` UART write/read from POORIA.
  3. Bearer token auth rejection + path traversal rejection.
  4. Bridge watchdog auto-estop on idle timeout.
  5. Real loopback MQTT 3.1.1 broker talking to POORIA `Mqtt.por` through
     `pooria-hw-bridge`'s raw-hex TCP relay (CONNECT/CONNACK/SUBSCRIBE/
     SUBACK/PUBLISH QoS 1/PUBACK/PINGREQ/PINGRESP/DISCONNECT).
"""
import json
import os
import pty
import re
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
POR_BIN = os.environ.get("POR_BIN", "por")
BRIDGE_BIN = os.environ.get("BRIDGE_BIN", str(ROOT / "pooria-hw-bridge"))


def start_bridge(*args):
    proc = subprocess.Popen(
        [BRIDGE_BIN, "--port", "0", *args],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    line = proc.stdout.readline().strip()
    m = re.search(r"port=(\d+)", line)
    if not m:
        err = proc.stderr.read()
        proc.kill()
        raise RuntimeError(f"bridge failed to start: {line!r} stderr={err!r}")
    return proc, int(m.group(1))


def rpc(port, obj):
    with socket.create_connection(("127.0.0.1", port), timeout=3) as s:
        s.sendall((json.dumps(obj) + "\n").encode())
        buf = b""
        while b"\n" not in buf:
            chunk = s.recv(4096)
            if not chunk:
                break
            buf += chunk
    return json.loads(buf.decode().strip())


def run_por_program(src_text, env=None):
    with tempfile.NamedTemporaryFile(
        mode="w", suffix=".por", dir=str(ROOT / "tests"), delete=False
    ) as tf:
        tf.write(src_text)
        path = tf.name
    try:
        full_env = os.environ.copy()
        if env:
            full_env.update(env)
        res = subprocess.run(
            [POR_BIN, "run", path],
            cwd=str(ROOT),
            env=full_env,
            capture_output=True,
            text=True,
            timeout=15,
        )
        if res.returncode != 0:
            raise AssertionError(
                f"por run failed ({res.returncode})\nSTDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}"
            )
        return res.stdout
    finally:
        os.unlink(path)


class MiniMqttBroker:
    """Minimal real MQTT 3.1.1 TCP broker for loopback wire verification."""

    def __init__(self, fragment=False, coalesce_ping=False, wrong_puback=False, binary_inbound=False):
        self.fragment = fragment
        self.coalesce_ping = coalesce_ping
        self.wrong_puback = wrong_puback
        self.binary_inbound = binary_inbound
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(2)
        self.port = self.sock.getsockname()[1]
        self.received_publishes = []
        self.received_publish_bytes = []
        self.received_subscribes = []
        self.saw_ping = False
        self.saw_disconnect = False
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _read_rem_len(self, conn):
        mult = 1
        val = 0
        while True:
            b = conn.recv(1)
            if not b:
                return None
            byte = b[0]
            val += (byte & 0x7F) * mult
            if (byte & 0x80) == 0:
                return val
            mult *= 128

    def _read_exact(self, conn, n):
        buf = b""
        while len(buf) < n:
            chunk = conn.recv(n - len(buf))
            if not chunk:
                return None
            buf += chunk
        return buf

    def _send(self, conn, data, fragment=None):
        if fragment is None:
            fragment = self.fragment
        if not fragment:
            conn.sendall(data)
            return
        # Delay each byte so the POORIA TCP relay really has to reassemble
        # fixed headers, remaining-length fields, and bodies across reads.
        for byte in data:
            conn.sendall(bytes([byte]))
            time.sleep(0.002)

    def _serve(self):
        conn, _ = self.sock.accept()
        with conn:
            while True:
                hdr = conn.recv(1)
                if not hdr:
                    break
                b0 = hdr[0]
                ptype = b0 >> 4
                flags = b0 & 0x0F
                rem = self._read_rem_len(conn)
                if rem is None:
                    break
                body = self._read_exact(conn, rem) if rem > 0 else b""
                if body is None:
                    break
                if ptype == 1:  # CONNECT
                    assert body[2:6] == b"MQTT" and body[6] == 4
                    self._send(conn, bytes([0x20, 0x02, 0x00, 0x00]))  # CONNACK ok
                elif ptype == 8:  # SUBSCRIBE
                    pid = int.from_bytes(body[0:2], "big")
                    tlen = int.from_bytes(body[2:4], "big")
                    topic = body[4 : 4 + tlen].decode()
                    self.received_subscribes.append(topic)
                    self._send(conn, bytes([0x90, 0x03, (pid >> 8) & 0xFF, pid & 0xFF, 0x00]))
                elif ptype == 3:  # PUBLISH
                    qos = (flags >> 1) & 0x03
                    tlen = int.from_bytes(body[0:2], "big")
                    topic = body[2 : 2 + tlen].decode()
                    pos = 2 + tlen
                    pid = None
                    if qos > 0:
                        pid = int.from_bytes(body[pos : pos + 2], "big")
                        pos += 2
                    raw_payload = body[pos:]
                    self.received_publish_bytes.append(raw_payload)
                    try:
                        payload = raw_payload.decode()
                    except UnicodeDecodeError:
                        payload = None
                    self.received_publishes.append((topic, payload, qos))
                    if qos == 1 and pid is not None:
                        ack_pid = pid + 1 if self.wrong_puback else pid
                        self._send(conn, bytes([0x40, 0x02, (ack_pid >> 8) & 0xFF, ack_pid & 0xFF]))
                elif ptype == 12:  # PINGREQ
                    self.saw_ping = True
                    pingresp = bytes([0xD0, 0x00])
                    if self.coalesce_ping or self.binary_inbound:
                        if self.binary_inbound:
                            topic = b"robots/ci/binary"
                            payload = b"\x00\x80\xffA"
                        else:
                            topic = b"robots/ci/telemetry"
                            payload = b"fragmented-ok"
                        body = len(topic).to_bytes(2, "big") + topic + payload
                        publish = bytes([0x30, len(body)]) + body
                        # The response and asynchronous message share one
                        # write; the client must retain the trailing packet.
                        self._send(conn, pingresp + publish, fragment=False)
                    else:
                        self._send(conn, pingresp)
                elif ptype == 14:  # DISCONNECT
                    self.saw_disconnect = True
                    break

    def close(self):
        self.thread.join(timeout=3)
        self.sock.close()


class MismatchedResponseServer:
    """JSON-lines peer that completes a handshake, then returns the wrong ID."""

    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(1)
        self.port = self.sock.getsockname()[1]
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _serve(self):
        conn, _ = self.sock.accept()
        with conn:
            stream = conn.makefile("rb")
            for _ in range(2):
                line = stream.readline()
                if not line:
                    break
                request = json.loads(line)
                request_id = request["id"]
                if request_id == 1:
                    response = {
                        "id": 1,
                        "ok": True,
                        "result": {
                            "backend": "host-linux",
                            "capabilities": {"tcp": True},
                        },
                    }
                else:
                    response = {"id": request_id + 100, "ok": True, "result": {}}
                conn.sendall((json.dumps(response) + "\n").encode())
            stream.close()

    def close(self):
        self.sock.close()
        self.thread.join(timeout=3)


def test_hal_rejects_mismatched_response():
    server = MismatchedResponseServer()
    try:
        out = run_por_program(
            f'''
use "../src/Core.por".
use "../src/Hal.por".
let dev as HalDevice be Hal.connect_bridge("127.0.0.1", {server.port}, "", 1000, Hal.profile_raspberry_pi()).
let failed as Bool be false.
attempt
  Hal.rpc_call(dev, "ping", {{}}).
rescue e as Error
  set failed to true.
end
assert(failed, "mismatched bridge response was accepted").
assert(not dev.connected, "mismatched response must invalidate bridge").
let disconnected as Bool be false.
attempt
  Hal.ping(dev).
rescue e as Error
  set disconnected to true.
end
assert(disconnected, "invalidated bridge cannot be reused").
print("HAL_BAD_RESPONSE=OK").
'''
        )
        assert "HAL_BAD_RESPONSE=OK" in out
    finally:
        server.close()
    print("PASS: mismatched HAL JSON-RPC response invalidates connection")


def test_example_05_bridge():
    proc, port = start_bridge("--sim", "--max-duty", "0.75", "--token", "ci-secret")
    try:
        res = subprocess.run(
            [POR_BIN, "run", str(ROOT / "examples" / "05_host_bridge_demo.por")],
            cwd=str(ROOT),
            env={**os.environ, "BRIDGE_HOST": "127.0.0.1", "BRIDGE_PORT": str(port), "BRIDGE_TOKEN": "ci-secret"},
            capture_output=True,
            text=True,
            timeout=15,
        )
        assert res.returncode == 0, res.stderr + res.stdout
        assert "GPIO 18 readback: true" in res.stdout
        assert "bridge-clamped duty: 0.75" in res.stdout
        assert "Bridge MPU-6050 WHO_AM_I: 104" in res.stdout
        # Unauthorized request must fail
        unauth = rpc(port, {"id": 99, "op": "ping", "token": "wrong"})
        assert unauth["ok"] is False and unauth["category"] == "safety"
        # Traversal path must fail
        trav = rpc(port, {"id": 100, "op": "uart.open", "token": "ci-secret", "params": {"path": "/dev/../etc/passwd", "baud": 115200}})
        assert trav["ok"] is False and trav["category"] == "validation"
    finally:
        proc.terminate()
        proc.wait(timeout=5)
    print("PASS: bridge demo + auth + path validation")


def test_real_pty_termios_uart():
    master_fd, slave_fd = pty.openpty()
    slave_path = os.ttyname(slave_fd)
    proc, port = start_bridge("--sim")
    try:
        # Echo responder on PTY master simulates an attached MCU serial port.
        stop_ev = threading.Event()

        def echo_mcu():
            while not stop_ev.is_set():
                try:
                    data = os.read(master_fd, 256)
                    if data:
                        os.write(master_fd, b"MCU:" + data)
                except OSError:
                    break

        t = threading.Thread(target=echo_mcu, daemon=True)
        t.start()

        out = run_por_program(
            f'''
use "../src/Bus.por".
use "../src/Hal.por".
let dev as HalDevice be Hal.connect_bridge("127.0.0.1", {port}, "", 2000, Hal.profile_arduino_uno()).
let u as UartPort be Bus.uart_open(dev, "{slave_path}", 115200).
Bus.uart_write(u, "HELLO").
let rx as Text be Bus.uart_read(u, 64, 500).
print("PTY_RX=" + rx).
assert(rx == "MCU:HELLO", "PTY termios roundtrip mismatch: " + rx).
Bus.uart_close(u).
Hal.close(dev).
'''
        )
        assert "PTY_RX=MCU:HELLO" in out
        stop_ev.set()
    finally:
        os.close(master_fd)
        os.close(slave_fd)
        proc.terminate()
        proc.wait(timeout=5)
    print("PASS: real POSIX PTY termios UART round-trip")


def test_binary_uart_hex():
    """Real termios byte transport; no microcontroller or physical board needed."""
    master_fd, slave_fd = pty.openpty()
    slave_path = os.ttyname(slave_fd)
    proc, port = start_bridge("--sim")
    stop_ev = threading.Event()

    def raw_echo():
        while not stop_ev.is_set():
            try:
                data = os.read(master_fd, 256)
                if data:
                    os.write(master_fd, data)
            except OSError:
                break

    thread = threading.Thread(target=raw_echo, daemon=True)
    thread.start()
    try:
        out = run_por_program(
            f'''
use Binary.
use "../src/Bus.por".
use "../src/Hal.por".
let dev as HalDevice be Hal.connect_bridge("127.0.0.1", {port}, "", 2000, Hal.profile_arduino_uno()).
let u as UartPort be Bus.uart_open(dev, "{slave_path}", 115200).
let expected as List[Any] be Bus.frame_encode([0, 128, 255, 1, 2]).
Bus.uart_write_bytes(u, expected).
let rx as List[Any] be [].
let attempts as Int be 0.
while len(rx) < len(expected) and attempts < 10 do
  set rx to Binary.concat(rx, Bus.uart_read_bytes(u, 64, 200)).
  set attempts to attempts + 1.
end
assert(len(rx) >= len(expected), "binary UART response was truncated").
assert(Binary.equal(Binary.slice(rx, 0, len(expected)), expected), "binary UART hex roundtrip mismatch").
Bus.uart_close(u).
Hal.close(dev).
print("BINARY_UART=OK").
'''
        )
        assert "BINARY_UART=OK" in out
    finally:
        stop_ev.set()
        os.close(master_fd)
        os.close(slave_fd)
        proc.terminate()
        proc.wait(timeout=5)
    print("PASS: real POSIX PTY binary UART hex round-trip")


def test_watchdog_auto_estop():
    proc, port = start_bridge("--sim", "--watchdog-ms", "200")
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=3) as s:
            s.sendall(b'{"id":1,"op":"pwm.duty","params":{"pin":5,"duty":0.6}}\n')
            r1 = json.loads(s.recv(4096).decode().strip())
            assert r1["ok"] is True
            # Stay idle longer than watchdog_ms
            time.sleep(0.45)
            s.sendall(b'{"id":2,"op":"ping"}\n')
            r2 = json.loads(s.recv(4096).decode().strip())
            assert r2["ok"] is True and r2["result"]["estop"] is True
            s.sendall(b'{"id":3,"op":"pwm.duty","params":{"pin":5,"duty":0.6}}\n')
            r3 = json.loads(s.recv(4096).decode().strip())
            assert r3["ok"] is True and r3["result"] == 0.0
    finally:
        proc.terminate()
        proc.wait(timeout=5)
    print("PASS: watchdog auto E-stop")


def test_mqtt_loopback_via_bridge():
    broker = MiniMqttBroker()
    proc, port = start_bridge("--sim")
    try:
        out = run_por_program(
            f'''
use "../src/Core.por".
use "../src/Hal.por".
use "../src/Mqtt.por".
let dev as HalDevice be Hal.connect_bridge("127.0.0.1", {port}, "", 2000, Hal.profile_raspberry_pi()).
let mq as MqttClient be Mqtt.new_bridge_client(dev, "127.0.0.1", {broker.port}, "pooria-ci", 30).
assert(Core.is_ok(Mqtt.connect(mq, "", "")), "MQTT CONNECT/CONNACK failed").
assert(Core.is_ok(Mqtt.subscribe(mq, "robots/+/telemetry", 0)), "MQTT SUBSCRIBE failed").
assert(Core.is_ok(Mqtt.publish(mq, "robots/ci/telemetry", "temp=25.5", 1, false)), "MQTT PUBLISH QoS1 failed").
assert(Mqtt.ping(mq), "MQTT PINGREQ/PINGRESP failed").
Mqtt.disconnect(mq).
Hal.close(dev).
print("MQTT_LOOPBACK=OK").
'''
        )
        assert "MQTT_LOOPBACK=OK" in out
        broker.close()
        assert broker.received_subscribes == ["robots/+/telemetry"]
        assert broker.received_publishes == [("robots/ci/telemetry", "temp=25.5", 1)]
        assert broker.saw_ping is True
        assert broker.saw_disconnect is True
    finally:
        proc.terminate()
        proc.wait(timeout=5)
    print("PASS: live loopback MQTT 3.1.1 wire protocol via bridge raw-hex relay")


def test_mqtt_fragmented_and_coalesced_loopback():
    broker = MiniMqttBroker(fragment=True, coalesce_ping=True)
    proc, port = start_bridge("--sim")
    try:
        out = run_por_program(
            f'''
use Conversion.
use "../src/Core.por".
use "../src/Hal.por".
use "../src/Mqtt.por".
let dev as HalDevice be Hal.connect_bridge("127.0.0.1", {port}, "", 2000, Hal.profile_raspberry_pi()).
let mq as MqttClient be Mqtt.new_bridge_client(dev, "127.0.0.1", {broker.port}, "pooria-fragmented", 30).
assert(Core.is_ok(Mqtt.connect(mq, "", "")), "fragmented CONNACK failed").
assert(Core.is_ok(Mqtt.subscribe(mq, "robots/+/telemetry", 0)), "fragmented SUBACK failed").
assert(Core.is_ok(Mqtt.publish(mq, "robots/ci/telemetry", "temp=25.5", 1, false)), "fragmented PUBACK failed").
assert(Mqtt.ping(mq), "fragmented PINGRESP failed").
let msg_res as Map[Any, Any] be Mqtt.poll_message(mq, 500).
assert(Core.is_ok(msg_res), "coalesced asynchronous PUBLISH was lost").
let msg as Map[Any, Any] be Conversion.expect_map(Core.unwrap(msg_res)).
assert(Conversion.expect_text(msg["payload"]) == "fragmented-ok", "coalesced PUBLISH payload mismatch").
Mqtt.disconnect(mq).
Hal.close(dev).
print("MQTT_FRAGMENTED=OK").
'''
        )
        assert "MQTT_FRAGMENTED=OK" in out
        broker.close()
        assert broker.received_subscribes == ["robots/+/telemetry"]
        assert broker.received_publishes == [("robots/ci/telemetry", "temp=25.5", 1)]
        assert broker.saw_ping is True
    finally:
        broker.close()
        proc.terminate()
        proc.wait(timeout=5)
    print("PASS: fragmented and coalesced MQTT wire packets via bridge")


def test_mqtt_binary_payload_loopback():
    broker = MiniMqttBroker(binary_inbound=True)
    proc, port = start_bridge("--sim")
    try:
        out = run_por_program(
            f'''
use Binary.
use Conversion.
use "../src/Core.por".
use "../src/Hal.por".
use "../src/Mqtt.por".
let dev as HalDevice be Hal.connect_bridge("127.0.0.1", {port}, "", 2000, Hal.profile_raspberry_pi()).
let mq as MqttClient be Mqtt.new_bridge_client(dev, "127.0.0.1", {broker.port}, "pooria-binary", 30).
assert(Core.is_ok(Mqtt.connect(mq, "", "")), "binary MQTT CONNECT failed").
assert(Core.is_ok(Mqtt.publish_bytes(mq, "robots/ci/binary", [0, 128, 255, 65], 1, false)), "binary MQTT PUBLISH failed").
assert(Mqtt.ping(mq), "binary MQTT PINGREQ/PINGRESP failed").
let msg_res as Map[Any, Any] be Mqtt.poll_message(mq, 500).
assert(Core.is_ok(msg_res), "binary asynchronous PUBLISH was lost").
let msg as Map[Any, Any] be Conversion.expect_map(Core.unwrap(msg_res)).
assert(not Conversion.expect_bool(msg["payload_utf8"]), "non-UTF-8 broker payload was marked as text").
assert(Binary.equal(Conversion.expect_list(msg["payload_bytes"]), [0, 128, 255, 65]), "binary broker payload bytes mismatch").
assert(Conversion.expect_text(msg["payload_hex"]) == "0080ff41", "binary broker payload hex mismatch").
Mqtt.disconnect(mq).
Hal.close(dev).
print("MQTT_BINARY=OK").
'''
        )
        assert "MQTT_BINARY=OK" in out
        broker.close()
        assert broker.received_publish_bytes == [b"\x00\x80\xffA"]
        assert broker.received_publishes == [("robots/ci/binary", None, 1)]
    finally:
        broker.close()
        proc.terminate()
        proc.wait(timeout=5)
    print("PASS: binary MQTT PUBLISH via bridge raw-hex relay")


def test_mqtt_rejects_mismatched_puback():
    broker = MiniMqttBroker(wrong_puback=True)
    proc, port = start_bridge("--sim")
    try:
        out = run_por_program(
            f'''
use "../src/Core.por".
use "../src/Hal.por".
use "../src/Mqtt.por".
let dev as HalDevice be Hal.connect_bridge("127.0.0.1", {port}, "", 2000, Hal.profile_raspberry_pi()).
let mq as MqttClient be Mqtt.new_bridge_client(dev, "127.0.0.1", {broker.port}, "pooria-bad-ack", 30).
assert(Core.is_ok(Mqtt.connect(mq, "", "")), "MQTT CONNECT failed").
let pub_res as Map[Any, Any] be Mqtt.publish(mq, "robots/ci/telemetry", "bad-ack", 1, false).
assert(not Core.is_ok(pub_res), "mismatched PUBACK was accepted").
assert(not mq.connected, "mismatched PUBACK must close the MQTT relay").
Mqtt.disconnect(mq).
Hal.close(dev).
print("MQTT_BAD_ACK=OK").
'''
        )
        assert "MQTT_BAD_ACK=OK" in out
        broker.close()
        assert broker.received_publishes == [("robots/ci/telemetry", "bad-ack", 1)]
    finally:
        broker.close()
        proc.terminate()
        proc.wait(timeout=5)
    print("PASS: mismatched MQTT PUBACK rejected and relay closed")


def main():
    test_hal_rejects_mismatched_response()
    test_example_05_bridge()
    test_real_pty_termios_uart()
    test_binary_uart_hex()
    test_watchdog_auto_estop()
    test_mqtt_loopback_via_bridge()
    test_mqtt_binary_payload_loopback()
    test_mqtt_fragmented_and_coalesced_loopback()
    test_mqtt_rejects_mismatched_puback()
    print("ALL BRIDGE INTEGRATION TESTS PASSED!")


if __name__ == "__main__":
    main()
