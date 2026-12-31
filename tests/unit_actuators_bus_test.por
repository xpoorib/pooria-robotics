# Unit tests: Servo, DC Motor, Stepper, UART/framing/CRC32, I2C, SPI.
use Binary.
use Conversion.
use "../src/Actuators.por".
use "../src/Bus.por".
use "../src/Core.por".
use "../src/Gpio.por".
use "../src/Hal.por".
use "../src/Safety.por".

let dev as HalDevice be Hal.new_sim(Hal.profile_esp32()).
let guard as SafetyGuard be Safety.new_guard(Safety.strict_limits(0.8, 2.0, 0)).
# Servo bounds + slew limiting + estop stop.
let srv as Servo be Actuators.new_servo(dev, 13, guard, 0.0, 180.0, 500.0, 2500.0).
assert(Core.approx_eq(Actuators.servo_write(srv, 180.0), 170.0, 0.01), "servo upper safety clamp").
assert(Core.approx_eq(Actuators.servo_write(srv, 0.0), 10.0, 0.01), "servo lower safety clamp").
let s_next as Num be Actuators.servo_write_slewed(srv, 150.0, 0.1).
assert(s_next > 10.0 and s_next <= 46.01, "servo slewed step").
# DC motor H-bridge, deadband, clamp, inversion, brake, estop.
let m as DcMotor be Actuators.new_dc_motor("left", dev, guard, 12, 14, 27, false, 1000).
assert(Actuators.motor_set_speed(m, 0.01) == 0.0, "deadband coasts motor").
assert(Core.approx_eq(Actuators.motor_set_speed(m, 1.0), 0.8, 0.001), "motor speed clamped").
assert(Gpio.digital_read(dev, 14) and not Gpio.digital_read(dev, 27), "forward dir pins").
assert(Core.approx_eq(Actuators.motor_set_speed(m, -0.5), -0.5, 0.001), "reverse speed").
assert(not Gpio.digital_read(dev, 14) and Gpio.digital_read(dev, 27), "reverse dir pins").
Actuators.motor_brake(m).
assert(m.braked and m.speed == 0.0, "motor brake state").
Actuators.motor_set_speed(m, 0.6).
# Stepper kinematics & E-stop disable.
let st as Stepper be Actuators.new_stepper("base", dev, guard, 25, 26, 33, 200, 16).
assert(Actuators.stepper_move_steps(st, 800, 500.0) == 800, "stepper +800 steps").
assert(Core.approx_eq(Actuators.stepper_angle_deg(st), 90.0, 0.001), "800/3200 = 90 deg").
Safety.trigger_estop(guard, "actuator test").
assert(m.speed == 0.0, "estop zeroed DC motor").
assert(not st.enabled, "estop disabled stepper").
Safety.reset_estop(guard, true, "resume").
# Serial/UART + CRC-32 framed packets.
let uart as UartPort be Bus.uart_open(dev, "/dev/ttyUSB0", 115200).
Bus.uart_write_line(uart, "PING").
assert(Bus.sim_uart_drain_tx(dev, "/dev/ttyUSB0") == "PING\n", "UART TX captured").
Bus.sim_uart_feed(dev, "/dev/ttyUSB0", "PONG\n").
assert(Bus.uart_read(uart, 16, 100) == "PONG\n", "UART RX read").
# Binary UART uses the same byte queue and preserves non-UTF-8 values.
let binary_frame as List[Any] be Bus.frame_encode([0, 128, 255, 1]).
assert(Bus.uart_write_bytes(uart, binary_frame) == len(binary_frame), "binary UART write length").
assert(Binary.equal(Bus.sim_uart_drain_tx_bytes(dev, "/dev/ttyUSB0"), binary_frame), "binary UART TX preserved").
Bus.sim_uart_feed_bytes(dev, "/dev/ttyUSB0", [0, 128, 255, 65]).
assert(Binary.equal(Bus.uart_read_bytes(uart, 4, 100), [0, 128, 255, 65]), "binary UART RX preserved").
Bus.uart_close(uart).
let frame as List[Any] be Bus.frame_encode([1, 2, 3, 4]).
let dec_ok as Map[Any, Any] be Bus.frame_decode(frame).
assert(Core.is_ok(dec_ok), "CRC frame valid").
assert(Binary.equal(Conversion.expect_list(Core.unwrap(dec_ok)), [1, 2, 3, 4]), "CRC frame payload intact").
let bad_frame as List[Any] be Binary.copy(frame).
set bad_frame[5] to 99.
assert(not Core.is_ok(Bus.frame_decode(bad_frame)), "corrupted CRC frame rejected").
# I2C scan / read / write / NACK.
let i2c as I2cBus be Bus.i2c_open(dev, "/dev/i2c-1").
Bus.sim_i2c_attach(dev, 104, { "117": 104 }).
Bus.sim_i2c_attach(dev, 118, { "208": 88 }).
let found as List[Any] be Bus.i2c_scan(i2c).
assert(len(found) == 2 and found[0] == 104 and found[1] == 118, "I2C scan sorted").
Bus.i2c_write_reg(i2c, 104, 107, 0).
assert(Bus.i2c_read_reg(i2c, 104, 107) == 0, "I2C write/read reg").
let nack as Bool be false.
attempt
  Bus.i2c_read_reg(i2c, 34, 0).
rescue e as Error
  set nack to true.
end
assert(nack, "unattached I2C addr raises NACK").
# SPI loopback & custom response.
let spi as SpiBus be Bus.spi_open(dev, "/dev/spidev0.0", 1000000, 0).
let loop_rx as List[Any] be Bus.spi_transfer(spi, [159, 0, 0]).
assert(Binary.equal(loop_rx, [159, 0, 0]), "SPI loopback").
Bus.sim_spi_set_response(dev, "/dev/spidev0.0", [170, 187, 204]).
assert(Binary.equal(Bus.spi_transfer(spi, [1, 2, 3]), [170, 187, 204]), "SPI custom response").
print("unit_actuators_bus_test: PASS").
