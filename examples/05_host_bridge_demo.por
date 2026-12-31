# Example 05: Live Host Hardware Bridge Demo (TCP JSON-lines RPC)
# Run bridge first:
#   ./pooria-hw-bridge --sim --port 8765
# Then:
#   ./por run examples/05_host_bridge_demo.por
use Conversion.
use Files.
use "../src/Bus.por".
use "../src/Diagnostics.por".
use "../src/Gpio.por".
use "../src/Hal.por".
use "../src/Pwm.por".
use "../src/Safety.por".
use "../src/Sensors.por".

print("=== POORIA Robotics: Example 05 - Host Hardware Bridge Demo ===").
let host as Text be Files.env_or("BRIDGE_HOST", "127.0.0.1").
let port as Int be to_int(Files.env_or("BRIDGE_PORT", "8765")).
let token as Text be Files.env_or("BRIDGE_TOKEN", "").
let dev as HalDevice be Hal.connect_bridge(host, port, token, 2000, Hal.profile_raspberry_pi()).
let guard as SafetyGuard be Safety.new_guard(Safety.default_limits()).
print("Ping: " + to_text(Hal.ping(dev))).
print("Discovery: " + to_text(Diagnostics.discover(dev))).
Gpio.set_mode(dev, 18, Gpio.MODE_OUTPUT).
Gpio.digital_write(dev, 18, true).
print("GPIO 18 readback: " + to_text(Gpio.digital_read(dev, 18))).
let ch as PwmChannel be Pwm.open(dev, 12, 1000, 1.0).
let clamped as Num be Pwm.set_duty(ch, 0.99).
print("PWM requested 0.99, bridge-clamped duty: " + to_text(clamped)).
let i2c as I2cBus be Bus.i2c_open(dev, "/dev/i2c-1").
print("Bridge I2C scan: " + to_text(Bus.i2c_scan(i2c))).
let imu as Mpu6050 be Sensors.mpu6050_open(i2c, 104).
print("Bridge MPU-6050 WHO_AM_I: " + to_text(Sensors.mpu6050_who_am_i(imu))).
# Test E-stop latch and explicit reset.
Hal.bridge_estop(dev, "demo verification").
print("After estop, ping: " + to_text(Hal.ping(dev))).
Hal.rpc_call(dev, "estop.reset", { "confirm": true }).
print("After reset, ping: " + to_text(Hal.ping(dev))).
Hal.close(dev).
print("Done.").
