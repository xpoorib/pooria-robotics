# Diagnostics and device discovery module.
use Collections.
use Conversion.
use JSON.
use Time.
use "Core.por".
use "Hal.por".
use "Safety.por".

function board_matrix() as List[Any]
  return [{ "id": "sim-generic", "name": "POORIA Virtual Robotics Board", "direct_pooria_exec": false, "status": "tested-sim", "notes": "Hardware-independent simulation exercised on every CI run" }, { "id": "linux-host-bridge", "name": "Linux Host Bridge (pooria-hw-bridge)", "direct_pooria_exec": false, "status": "tested-loopback-and-pty", "notes": "TCP JSON-RPC + termios PTY + raw TCP MQTT relay tested in CI; physical /dev/gpiochip, /dev/i2c, /dev/spidev require board" }, { "id": "raspberry-pi", "name": "Raspberry Pi 4 / 5 (Linux)", "direct_pooria_exec": false, "status": "implemented-untested-hw", "notes": "Runs stock por + pooria-hw-bridge via Linux chardev GPIO, i2c-dev, spidev, sysfs PWM; physical Pi not tested in CI" }, { "id": "arduino-uno", "name": "Arduino Uno R3 (ATmega328P)", "direct_pooria_exec": false, "status": "companion-firmware-untested-hw", "notes": "POORIA cannot target AVR. Companion sketch implements a serial JSON-lines subset; no host sketch-to-RPC adapter is implemented" }, { "id": "esp32-devkit", "name": "ESP32 DevKit v1", "direct_pooria_exec": false, "status": "companion-firmware-untested-hw", "notes": "POORIA cannot target Xtensa/RISC-V bare metal. Companion sketch implements a serial JSON-lines subset; no Wi-Fi TCP listener or host adapter" }, { "id": "rp2040", "name": "Raspberry Pi Pico (RP2040)", "direct_pooria_exec": false, "status": "planned", "notes": "Companion firmware planned; no native POORIA MCU backend" }].
end

function discover(dev as HalDevice) as Map[Any, Any]
  if Hal.is_sim(dev) then
    return { "backend": "sim", "board": dev.profile.id, "serial_ports": ["/dev/ttySIM0"], "i2c_buses": ["/dev/i2c-sim0"], "spi_devices": ["/dev/spidev-sim0.0"], "gpio_chips": ["/dev/gpiochip-sim0"], "pwm_chips": ["/sys/class/pwm/pwmchip-sim0"], "wifi_interfaces": ["wlan-sim0"], "bluetooth_adapters": ["hci-sim0"] }.
  end
  return Conversion.expect_map(Hal.rpc_call(dev, "discover", {})).
end

function self_test(dev as HalDevice, guard as SafetyGuard) as Map[Any, Any]
  let checks as List[Any] be [].
  let all_ok as Bool be true.
  # 1. Ping backend.
  attempt
    let pong as Map[Any, Any] be Hal.ping(dev).
    Collections.push(checks, { "name": "hal_ping", "ok": true, "detail": pong }).
  rescue e as Error
    set all_ok to false.
    Collections.push(checks, { "name": "hal_ping", "ok": false, "detail": e.message }).
  end
  # 2. Discovery probe.
  attempt
    let found as Map[Any, Any] be discover(dev).
    Collections.push(checks, { "name": "device_discovery", "ok": true, "detail": found }).
  rescue e as Error
    set all_ok to false.
    Collections.push(checks, { "name": "device_discovery", "ok": false, "detail": e.message }).
  end
  # 3. Safety state report.
  let safety_ok as Bool be not guard.estop_active.
  Collections.push(checks, { "name": "safety_ready", "ok": safety_ok, "detail": Safety.status_map(guard) }).
  return { "sdk": Core.SDK_NAME, "version": Core.SDK_VERSION, "timestamp_ms": Time.now(), "backend": dev.backend, "board": dev.profile.id, "ok": all_ok and safety_ok, "checks": checks }.
end

function report_json(dev as HalDevice, guard as SafetyGuard) as Text
  return JSON.stringify_pretty(self_test(dev, guard)).
end
