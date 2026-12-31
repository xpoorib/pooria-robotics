# Unit tests: Temperature, Distance, IMU (MPU-6050), and Motion sensors.
use Conversion.
use "../src/Bus.por".
use "../src/Core.por".
use "../src/Gpio.por".
use "../src/Hal.por".
use "../src/Sensors.por".

let dev as HalDevice be Hal.new_sim(Hal.profile_esp32()).
# TMP36 / LM35.
Gpio.sim_set_voltage(dev, 34, 0.75).
assert(Core.approx_eq(Sensors.read_tmp36_c(dev, 34), 25.0, 0.05), "TMP36 0.75V = 25C").
Gpio.sim_set_voltage(dev, 35, 0.25).
assert(Core.approx_eq(Sensors.read_lm35_c(dev, 35), 25.0, 0.05), "LM35 0.25V = 25C").
# DHT22 positive, negative, and bad checksum.
let dht_pos as Map[Any, Any] be Sensors.parse_dht22_frame([2, 38, 0, 245, 29]).
assert(Core.is_ok(dht_pos), "DHT22 valid positive").
let dp as Map[Any, Any] be Conversion.expect_map(Core.unwrap(dht_pos)).
assert(Core.approx_eq(Conversion.expect_num(dp["temp_c"]), 24.5, 0.01), "DHT22 temp 24.5").
assert(Core.approx_eq(Conversion.expect_num(dp["humidity_pct"]), 55.0, 0.01), "DHT22 hum 55.0").
let dht_neg as Map[Any, Any] be Sensors.parse_dht22_frame([1, 244, 128, 52, 169]).
assert(Core.is_ok(dht_neg), "DHT22 valid negative").
assert(Core.approx_eq(Conversion.expect_num(Conversion.expect_map(Core.unwrap(dht_neg))["temp_c"]), -5.2, 0.01), "DHT22 temp -5.2").
assert(not Core.is_ok(Sensors.parse_dht22_frame([2, 38, 0, 245, 0])), "DHT22 bad checksum rejected").
# BMP280 compensation datasheet sanity check.
let bmp_c as Num be Sensors.bmp280_compensate_temp_c(519888, 27504, 26435, -1000).
assert(bmp_c > 24.0 and bmp_c < 26.0, "BMP280 datasheet vector ~25.08C").
# HC-SR04 ultrasonic & out-of-range check.
Sensors.sim_set_echo_distance_cm(dev, 18, 50.0, 20.0).
let dist as Map[Any, Any] be Sensors.read_hcsr04_cm(dev, 5, 18, 20.0).
assert(Core.is_ok(dist) and Core.approx_eq(Conversion.expect_num(Core.unwrap(dist)), 50.0, 0.05), "HC-SR04 50cm").
assert(not Core.is_ok(Sensors.hcsr04_cm_from_pulse_us(50.0, 20.0)), "HC-SR04 rejects too-short echo").
# Sharp IR.
let ir as Map[Any, Any] be Sensors.sharp_ir_cm_from_volts(1.25).
assert(Core.is_ok(ir) and Conversion.expect_num(Core.unwrap(ir)) > 15.0 and Conversion.expect_num(Core.unwrap(ir)) < 30.0, "Sharp IR curve").
assert(not Core.is_ok(Sensors.sharp_ir_cm_from_volts(0.1)), "Sharp IR out-of-range rejected").
# MPU-6050 6-axis IMU, gyro bias calibration, and orientation filter.
let i2c as I2cBus be Bus.i2c_open(dev, "/dev/i2c-1").
Bus.sim_i2c_attach(dev, 104, Sensors.sim_make_mpu6050_regs(0.0, 0.0, 1.0, 2.0, -1.0, 0.5, 24.0)).
let imu as Mpu6050 be Sensors.mpu6050_open(i2c, 104).
assert(Sensors.mpu6050_who_am_i(imu) == 104, "MPU-6050 WHO_AM_I").
Sensors.mpu6050_calibrate_gyro(imu, 4).
let r as ImuReading be Sensors.mpu6050_read(imu).
assert(Core.approx_eq(r.az_g, 1.0, 0.01), "IMU az = 1g").
assert(Core.approx_eq(r.gx_dps, 0.0, 0.05), "calibrated gx ~ 0").
assert(Core.approx_eq(r.temp_c, 24.0, 0.1), "IMU die temp").
let orient as ImuOrientation be Sensors.mpu6050_update_orientation(imu, r, 0.01).
assert(Core.approx_eq(orient.roll_deg, 0.0, 0.1) and Core.approx_eq(orient.pitch_deg, 0.0, 0.1), "flat IMU roll/pitch = 0").
# PIR motion detector.
Gpio.sim_set_input(dev, 21, true).
assert(Sensors.read_motion_detected(dev, 21), "PIR motion high").
print("unit_sensors_test: PASS").
