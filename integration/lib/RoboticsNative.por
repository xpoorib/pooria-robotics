# RoboticsNative module: optional in-process native bindings shipped only in
# the custom `por-robotics` binary built by integration/build.sh.
# Stock `por` programs should use Hal + pooria-hw-bridge instead.
native rob_serial_open(path as Text, baud as Int) as Int.

native rob_serial_write(handle as Int, data as Text) as Int.

native rob_serial_read(handle as Int, max_bytes as Int, timeout_ms as Int) as Text.

native rob_serial_close(handle as Int) as Bool.

native rob_tcp_send_hex(sock as Int, hex as Text) as Int.

native rob_tcp_recv_hex(sock as Int, max_bytes as Int, timeout_ms as Int) as Text.

native rob_discover_serial() as List[Any].

function serial_open(path as Text, baud as Int) as Int
  return rob_serial_open(path, baud).
end

function serial_write(handle as Int, data as Text) as Int
  return rob_serial_write(handle, data).
end

function serial_read(handle as Int, max_bytes as Int, timeout_ms as Int) as Text
  return rob_serial_read(handle, max_bytes, timeout_ms).
end

function serial_close(handle as Int) as Bool
  return rob_serial_close(handle).
end

function tcp_send_hex(sock as Int, hex as Text) as Int
  return rob_tcp_send_hex(sock, hex).
end

function tcp_recv_hex(sock as Int, max_bytes as Int, timeout_ms as Int) as Text
  return rob_tcp_recv_hex(sock, max_bytes, timeout_ms).
end

function discover_serial() as List[Any]
  return rob_discover_serial().
end
