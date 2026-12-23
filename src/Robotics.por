# POORIA Robotics - official robotics, embedded systems, and IoT SDK facade.
#
# Import focused modules directly for full typed APIs:
#   use "src/Core".
#   use "src/Safety".
#   use "src/Hal".
#   use "src/Gpio".
#   use "src/Pwm".
#   use "src/Actuators".
#   use "src/Bus".
#   use "src/Sensors".
#   use "src/Comms".
#   use "src/Mqtt".
#   use "src/Iot".
#   use "src/Control".
#   use "src/Kinematics".
#   use "src/Motion".
#   use "src/Sim".
#   use "src/Diagnostics".
use "Core".
use "Diagnostics".
use "Hal".
use "Safety".

function version() as Text
  return Core.SDK_VERSION.
end

function name() as Text
  return Core.SDK_NAME.
end

function capabilities() as Map[Any, Any]
  return { "gpio": true, "digital_analog_io": true, "pwm": true, "servo_motor_stepper": true, "serial_uart": true, "i2c": true, "spi": true, "temperature_distance_sensors": true, "imu_motion_sensors": true, "wifi_ble_abstractions": true, "mqtt_311": true, "iot_device_management": true, "pid_control": true, "kinematics_diff_drive_and_arm": true, "simulation": true, "discovery_diagnostics": true, "safety_limits_and_estop": true, "direct_mcu_pooria_execution": false }.
end

function boards() as List[Any]
  return Diagnostics.board_matrix().
end

function sim_device() as HalDevice
  return Hal.new_sim(Hal.profile_sim_generic()).
end

function default_safety() as SafetyGuard
  return Safety.new_guard(Safety.default_limits()).
end

function diagnose(dev as HalDevice, guard as SafetyGuard) as Map[Any, Any]
  return Diagnostics.self_test(dev, guard).
end
