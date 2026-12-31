# Sensors module: Temperature, Distance, IMU (MPU-6050), and Motion sensors.
use Collections.
use Conversion.
use Math.
use "Bus.por".
use "Control.por".
use "Core.por".
use "Gpio.por".
use "Hal.por".

type ImuReading { ax_g as Num, ay_g as Num, az_g as Num, gx_dps as Num, gy_dps as Num, gz_dps as Num, temp_c as Num }

type ImuOrientation { roll_deg as Num, pitch_deg as Num }

type Mpu6050 { bus as I2cBus, addr as Int, accel_scale as Num, gyro_scale as Num, gx_bias as Num, gy_bias as Num, gz_bias as Num, roll_filter as ComplementaryFilter, pitch_filter as ComplementaryFilter }

# --- Temperature sensors ------------------------------------------------
# TMP36 analog sensor: 10 mV/C with 500 mV offset at 0 C.
function tmp36_c_from_volts(volts as Num) as Num
  return (volts - 0.5) * 100.0.
end

function read_tmp36_c(dev as HalDevice, pin as Int) as Num
  return tmp36_c_from_volts(Gpio.analog_read_voltage(dev, pin)).
end

# LM35 analog sensor: 10 mV/C, 0 mV at 0 C.
function lm35_c_from_volts(volts as Num) as Num
  return volts * 100.0.
end

function read_lm35_c(dev as HalDevice, pin as Int) as Num
  return lm35_c_from_volts(Gpio.analog_read_voltage(dev, pin)).
end

# DHT22 5-byte payload parser with checksum validation.
# Returns ok_result({"temp_c": Num, "humidity_pct": Num}) or err_result.
function parse_dht22_frame(bytes as List[Any]) as Map[Any, Any]
  if len(bytes) != 5 then
    return Core.err_result(Core.ERR_PROTOCOL, "DHT22 frame must be exactly 5 bytes").
  end
  let b0 as Int be Core.require_byte(Conversion.expect_int(bytes[0])).
  let b1 as Int be Core.require_byte(Conversion.expect_int(bytes[1])).
  let b2 as Int be Core.require_byte(Conversion.expect_int(bytes[2])).
  let b3 as Int be Core.require_byte(Conversion.expect_int(bytes[3])).
  let b4 as Int be Core.require_byte(Conversion.expect_int(bytes[4])).
  let checksum as Int be (b0 + b1 + b2 + b3) % 256.
  if checksum != b4 then
    return Core.err_result(Core.ERR_PROTOCOL, "DHT22 checksum mismatch").
  end
  let hum_raw as Int be b0 * 256 + b1.
  let neg as Bool be b2 >= 128.
  let t_hi as Int be b2.
  if neg then
    set t_hi to b2 - 128.
  end
  let t_raw as Int be t_hi * 256 + b3.
  let temp_c as Num be Core.i_to_n(t_raw) * 0.1.
  if neg then
    set temp_c to 0.0 - temp_c.
  end
  return Core.ok_result({ "temp_c": temp_c, "humidity_pct": Core.i_to_n(hum_raw) * 0.1 }).
end

# BMP280/BME280 integer temperature compensation using Bosch datasheet formula.
function bmp280_compensate_temp_c(adc_t as Int, dig_t1 as Int, dig_t2 as Int, dig_t3 as Int) as Num
  let var1 as Num be (Core.i_to_n(adc_t) / 16384.0 - Core.i_to_n(dig_t1) / 1024.0) * Core.i_to_n(dig_t2).
  let d as Num be Core.i_to_n(adc_t) / 131072.0 - Core.i_to_n(dig_t1) / 8192.0.
  let var2 as Num be d * d * Core.i_to_n(dig_t3).
  let t_fine as Num be var1 + var2.
  return t_fine / 5120.0.
end

# --- Distance sensors ---------------------------------------------------
# HC-SR04 ultrasonic: converts echo pulse width in microseconds to centimeters.
# Uses temperature-compensated speed of sound (default 20 C => 343.2 m/s).
function hcsr04_cm_from_pulse_us(pulse_us as Num, temp_c as Num) as Map[Any, Any]
  if pulse_us < 100.0 or pulse_us > 25000.0 then
    return Core.err_result(Core.ERR_LIMIT, "HC-SR04 echo pulse out of range 100..25000 us").
  end
  let speed_mps as Num be 331.3 + 0.606 * temp_c.
  let speed_cm_per_us as Num be speed_mps / 10000.0.
  let cm as Num be pulse_us * speed_cm_per_us * 0.5.
  return Core.ok_result(cm).
end

function read_hcsr04_cm(dev as HalDevice, trig_pin as Int, echo_pin as Int, temp_c as Num) as Map[Any, Any]
  Core.require_pin(trig_pin, dev.profile.max_gpio_pin).
  Core.require_pin(echo_pin, dev.profile.max_gpio_pin).
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "ultrasonic:" + to_text(echo_pin)).
    let key as Text be to_text(echo_pin).
    if not Collections.has(dev.sim_analog_in, "echo:" + key) then
      return Core.err_result(Core.ERR_TIMEOUT, "no simulated echo pulse configured on pin " + key).
    end
    let pulse as Num be Conversion.expect_num(dev.sim_analog_in["echo:" + key]).
    return hcsr04_cm_from_pulse_us(pulse, temp_c).
  end
  let res as Any be Hal.rpc_call(dev, "sensor.hcsr04", { "trig": trig_pin, "echo": echo_pin, "temp_c": temp_c }).
  return Core.ok_result(Conversion.expect_num(res)).
end

function sim_set_echo_distance_cm(dev as HalDevice, echo_pin as Int, distance_cm as Num, temp_c as Num) as Void
  let speed_mps as Num be 331.3 + 0.606 * temp_c.
  let pulse_us as Num be distance_cm * 2.0 * 10000.0 / speed_mps.
  set dev.sim_analog_in["echo:" + to_text(echo_pin)] to pulse_us.
end

# Sharp GP2Y0A21YK0F IR analog distance estimate (10..80 cm typical).
function sharp_ir_cm_from_volts(volts as Num) as Map[Any, Any]
  if volts < 0.35 or volts > 3.1 then
    return Core.err_result(Core.ERR_LIMIT, "Sharp IR voltage outside valid curve [0.35, 3.1] V").
  end
  let cm as Num be 27.86 * Math.pow(volts, -1.15).
  return Core.ok_result(Core.clamp_num(cm, 10.0, 80.0)).
end

# VL53L0X/generic I2C 16-bit big-endian millimeter distance read helper.
function read_i2c_distance_mm(bus as I2cBus, addr as Int, reg_hi as Int) as Int
  let pair as List[Any] be Bus.i2c_read_block(bus, addr, reg_hi, 2).
  return Core.decode_u16_be(Conversion.expect_int(pair[0]), Conversion.expect_int(pair[1])).
end

# --- IMU (MPU-6050 6-axis accel + gyro + die temp) ----------------------
function mpu6050_open(bus as I2cBus, addr as Int) as Mpu6050
  Core.require_i2c_addr(addr).
  # Wake device from sleep (PWR_MGMT_1 = 0x6B -> 0x00).
  Bus.i2c_write_reg(bus, addr, 107, 0).
  return Mpu6050 { bus: bus, addr: addr, accel_scale: 16384.0, gyro_scale: 131.0, gx_bias: 0.0, gy_bias: 0.0, gz_bias: 0.0, roll_filter: Control.new_complementary(0.96), pitch_filter: Control.new_complementary(0.96) }.
end

function mpu6050_who_am_i(imu as Mpu6050) as Int
  return Bus.i2c_read_reg(imu.bus, imu.addr, 117).
end

function mpu6050_parse_14(raw as List[Any], accel_scale as Num, gyro_scale as Num) as ImuReading
  if len(raw) != 14 then
    Core.raise_robotics(Core.ERR_PROTOCOL, "MPU-6050 burst read must be 14 bytes").
  end
  let ax as Int be Core.decode_i16_be(Conversion.expect_int(raw[0]), Conversion.expect_int(raw[1])).
  let ay as Int be Core.decode_i16_be(Conversion.expect_int(raw[2]), Conversion.expect_int(raw[3])).
  let az as Int be Core.decode_i16_be(Conversion.expect_int(raw[4]), Conversion.expect_int(raw[5])).
  let t as Int be Core.decode_i16_be(Conversion.expect_int(raw[6]), Conversion.expect_int(raw[7])).
  let gx as Int be Core.decode_i16_be(Conversion.expect_int(raw[8]), Conversion.expect_int(raw[9])).
  let gy as Int be Core.decode_i16_be(Conversion.expect_int(raw[10]), Conversion.expect_int(raw[11])).
  let gz as Int be Core.decode_i16_be(Conversion.expect_int(raw[12]), Conversion.expect_int(raw[13])).
  return ImuReading { ax_g: Core.i_to_n(ax) / accel_scale, ay_g: Core.i_to_n(ay) / accel_scale, az_g: Core.i_to_n(az) / accel_scale, gx_dps: Core.i_to_n(gx) / gyro_scale, gy_dps: Core.i_to_n(gy) / gyro_scale, gz_dps: Core.i_to_n(gz) / gyro_scale, temp_c: Core.i_to_n(t) / 340.0 + 36.53 }.
end

function mpu6050_read(imu as Mpu6050) as ImuReading
  let raw as List[Any] be Bus.i2c_read_block(imu.bus, imu.addr, 59, 14).
  let r as ImuReading be mpu6050_parse_14(raw, imu.accel_scale, imu.gyro_scale).
  return ImuReading { ax_g: r.ax_g, ay_g: r.ay_g, az_g: r.az_g, gx_dps: r.gx_dps - imu.gx_bias, gy_dps: r.gy_dps - imu.gy_bias, gz_dps: r.gz_dps - imu.gz_bias, temp_c: r.temp_c }.
end

function mpu6050_calibrate_gyro(imu as Mpu6050, samples as Int) as Map[Any, Any]
  if samples < 1 then
    Core.raise_robotics(Core.ERR_VALIDATION, "calibration samples must be >= 1").
  end
  let sx as Num be 0.0.
  let sy as Num be 0.0.
  let sz as Num be 0.0.
  for i from 1 to samples do
    let raw as List[Any] be Bus.i2c_read_block(imu.bus, imu.addr, 59, 14).
    let r as ImuReading be mpu6050_parse_14(raw, imu.accel_scale, imu.gyro_scale).
    set sx to sx + r.gx_dps.
    set sy to sy + r.gy_dps.
    set sz to sz + r.gz_dps.
  end
  set imu.gx_bias to sx / Core.i_to_n(samples).
  set imu.gy_bias to sy / Core.i_to_n(samples).
  set imu.gz_bias to sz / Core.i_to_n(samples).
  return { "gx_bias": imu.gx_bias, "gy_bias": imu.gy_bias, "gz_bias": imu.gz_bias }.
end

function accel_tilt_deg(r as ImuReading) as ImuOrientation
  let roll as Num be Core.rad_to_deg(Math.atan2(r.ay_g, r.az_g)).
  let denom as Num be Math.sqrt(r.ay_g * r.ay_g + r.az_g * r.az_g).
  let pitch as Num be Core.rad_to_deg(Math.atan2(0.0 - r.ax_g, denom)).
  return ImuOrientation { roll_deg: roll, pitch_deg: pitch }.
end

function mpu6050_update_orientation(imu as Mpu6050, r as ImuReading, dt_s as Num) as ImuOrientation
  let tilt as ImuOrientation be accel_tilt_deg(r).
  let roll as Num be Control.complementary_update(imu.roll_filter, tilt.roll_deg, r.gx_dps, dt_s).
  let pitch as Num be Control.complementary_update(imu.pitch_filter, tilt.pitch_deg, r.gy_dps, dt_s).
  return ImuOrientation { roll_deg: roll, pitch_deg: pitch }.
end

# Populate a simulated MPU-6050 register map with 14-byte sensor payload + WHO_AM_I (0x68).
function sim_make_mpu6050_regs(ax_g as Num, ay_g as Num, az_g as Num, gx_dps as Num, gy_dps as Num, gz_dps as Num, temp_c as Num) as Map[Any, Any]
  let regs as Map[Any, Any] be { "117": 104, "107": 64 }.
  let vals as List[Any] be [Math.round(ax_g * 16384.0), Math.round(ay_g * 16384.0), Math.round(az_g * 16384.0), Math.round((temp_c - 36.53) * 340.0), Math.round(gx_dps * 131.0), Math.round(gy_dps * 131.0), Math.round(gz_dps * 131.0)].
  let reg as Int be 59.
  for v in vals do
    let iv as Int be Conversion.expect_int(v).
    let uv as Int be iv.
    if uv < 0 then
      set uv to uv + 65536.
    end
    set regs[to_text(reg)] to uv / 256.
    set regs[to_text(reg + 1)] to uv % 256.
    set reg to reg + 2.
  end
  return regs.
end

# PIR / digital motion detector helper.
function read_motion_detected(dev as HalDevice, pin as Int) as Bool
  return Gpio.digital_read(dev, pin).
end
