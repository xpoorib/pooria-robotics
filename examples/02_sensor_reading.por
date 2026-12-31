# Example 02: Reading Temperature, Distance, and 6-Axis IMU Sensors (Simulation)
use Conversion.
use "../src/Bus.por".
use "../src/Core.por".
use "../src/Gpio.por".
use "../src/Hal.por".
use "../src/Sensors.por".

print("=== POORIA Robotics: Example 02 - Sensor Reading ===").
let board as HalDevice be Hal.new_sim(Hal.profile_esp32()).
# 1. Analog TMP36 & LM35 temperature sensors.
Gpio.sim_set_voltage(board, 34, 0.74).
Gpio.sim_set_voltage(board, 35, 0.24).
let tmp36_c as Num be Sensors.read_tmp36_c(board, 34).
let lm35_c as Num be Sensors.read_lm35_c(board, 35).
print("TMP36 temp: " + to_text(tmp36_c) + " C | LM35 temp: " + to_text(lm35_c) + " C").
# 2. DHT22 5-byte frame parsing (55.0% RH, 24.5 C, checksum = 2+38+0+245 = 285 -> 29).
let dht_res as Map[Any, Any] be Sensors.parse_dht22_frame([2, 38, 0, 245, 29]).
let dht_data as Map[Any, Any] be Conversion.expect_map(Core.unwrap(dht_res)).
print("DHT22 temp: " + to_text(dht_data["temp_c"]) + " C | humidity: " + to_text(dht_data["humidity_pct"]) + " %").
# 3. HC-SR04 ultrasonic distance with temperature compensation.
Sensors.sim_set_echo_distance_cm(board, 18, 42.5, tmp36_c).
let dist_res as Map[Any, Any] be Sensors.read_hcsr04_cm(board, 5, 18, tmp36_c).
print("HC-SR04 distance: " + to_text(Core.unwrap(dist_res)) + " cm").
# 4. Sharp IR analog distance estimate.
let ir_res as Map[Any, Any] be Sensors.sharp_ir_cm_from_volts(1.25).
print("Sharp IR distance: " + to_text(Core.unwrap(ir_res)) + " cm").
# 5. I2C bus scan + MPU-6050 6-axis IMU + complementary filter fusion.
let i2c as I2cBus be Bus.i2c_open(board, "/dev/i2c-1").
let imu_regs as Map[Any, Any] be Sensors.sim_make_mpu6050_regs(0.08, 0.02, 0.99, 1.5, -0.5, 0.2, 25.0).
Bus.sim_i2c_attach(board, 104, imu_regs).
print("I2C scan found addresses: " + to_text(Bus.i2c_scan(i2c))).
let imu as Mpu6050 be Sensors.mpu6050_open(i2c, 104).
print("MPU-6050 WHO_AM_I: " + to_text(Sensors.mpu6050_who_am_i(imu))).
let bias as Map[Any, Any] be Sensors.mpu6050_calibrate_gyro(imu, 5).
print("Calibrated gyro bias: " + to_text(bias)).
let reading as ImuReading be Sensors.mpu6050_read(imu).
let orient as ImuOrientation be Sensors.mpu6050_update_orientation(imu, reading, 0.02).
print("IMU accel=(" + to_text(reading.ax_g) + ", " + to_text(reading.ay_g) + ", " + to_text(reading.az_g) + ") g").
print("IMU orientation: roll=" + to_text(orient.roll_deg) + " deg, pitch=" + to_text(orient.pitch_deg) + " deg").
print("Done.").
