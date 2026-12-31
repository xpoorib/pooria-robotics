# POORIA Robotics - official robotics, embedded systems, and IoT SDK facade.
#
# Import focused modules directly for full typed APIs:
#   use "src/Core.por".
#   use "src/Safety.por".
#   use "src/Hal.por".
#   use "src/Gpio.por".
#   use "src/Pwm.por".
#   use "src/Actuators.por".
#   use "src/Bus.por".
#   use "src/Sensors.por".
#   use "src/Comms.por".
#   use "src/Mqtt.por".
#   use "src/Iot.por".
#   use "src/Control.por".
#   use "src/Kinematics.por".
#   use "src/Motion.por".
#   use "src/Sim.por".
#   use "src/Diagnostics.por".
use "Core.por".
use "Diagnostics.por".
use "Hal.por".
use "Safety.por".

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
