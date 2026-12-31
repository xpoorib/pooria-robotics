# API Reference Summary

All modules live under `src/` and compile cleanly on stock `pooria 0.1.0`.

| Module | Key Types & Functions |
|---|---|
| `Core` | `ok_result`, `err_result`, `is_ok`, `unwrap`, `raise_robotics`, `clamp_num`, `clamp_int`, `map_range`, `is_finite`, `require_pin`, `require_i2c_addr`, `require_byte`, `i_to_n`, `deg_to_rad`, `rad_to_deg`, `normalize_angle`, `acos`, `asin`, `bit_and`, `bit_or`, `decode_i16_be`, `decode_u16_be`, `safe_device_path` |
| `Safety` | `SafetyLimits`, `SafetyGuard`, `default_limits`, `strict_limits`, `new_guard`, `on_estop`, `trigger_estop`, `reset_estop`, `feed_watchdog`, `check_watchdog`, `assert_motion_allowed`, `clamp_motor_speed`, `slew_limit`, `clamp_servo_angle`, `report_current`, `status_map` |
| `Hal` | `BoardProfile`, `HalDevice`, `profile_sim_generic`, `profile_arduino_uno`, `profile_esp32`, `profile_raspberry_pi`, `profile_rp2040`, `new_sim`, `connect_bridge`, `close`, `device_status`, `require_capability`, `require_real_hardware`, `inject_fault`, `clear_fault`, `rpc_call`, `ping`, `bridge_estop` |
| `Gpio` | `Led`, `Button`, `set_mode`, `digital_write`, `digital_read`, `edge_count`, `analog_read_norm`, `analog_read_voltage`, `analog_read_raw`, `analog_write_norm`, `new_led`, `led_on`, `led_off`, `led_toggle`, `new_button`, `button_pressed` |
| `Pwm` | `PwmChannel`, `open`, `set_duty`, `set_pulse_us`, `get_duty`, `stop`, `disable` |
| `Actuators` | `Servo`, `DcMotor`, `Stepper`, `new_servo`, `servo_write`, `servo_write_slewed`, `new_dc_motor`, `motor_set_speed`, `motor_set_speed_slewed`, `motor_coast`, `motor_brake`, `new_stepper`, `stepper_enable`, `stepper_disable`, `stepper_move_steps`, `stepper_angle_deg` |
| `Bus` | `UartPort`, `I2cBus`, `SpiBus`, `uart_open`, `uart_write`, `uart_write_line`, `uart_read`, `uart_write_bytes`, `uart_read_bytes`, `uart_close`, `frame_encode`, `frame_decode`, `i2c_open`, `i2c_scan`, `i2c_write_reg`, `i2c_read_reg`, `i2c_read_block`, `spi_open`, `spi_transfer` |
| `Sensors` | `ImuReading`, `ImuOrientation`, `Mpu6050`, `read_tmp36_c`, `read_lm35_c`, `parse_dht22_frame`, `bmp280_compensate_temp_c`, `read_hcsr04_cm`, `sharp_ir_cm_from_volts`, `read_i2c_distance_mm`, `mpu6050_open`, `mpu6050_who_am_i`, `mpu6050_calibrate_gyro`, `mpu6050_read`, `mpu6050_update_orientation`, `read_motion_detected` |
| `Comms` | `wifi_scan`, `wifi_status`, `wifi_connect`, `wifi_disconnect`, `ble_scan`, `ble_connect`, `ble_write`, `ble_read`, `ble_disconnect` |
| `Mqtt` | `MqttBrokerSim`, `MqttClient`, `encode_connect`, `encode_publish`, `encode_publish_bytes`, `encode_subscribe`, `encode_puback`, `encode_pingreq`, `encode_disconnect`, `decode_packet`, `decode_stream_packet`, `topic_matches`, `new_sim_broker`, `new_sim_client`, `new_bridge_client`, `connect`, `subscribe`, `publish`, `publish_bytes`, `ping`, `poll_message`, `disconnect` |
| `Iot` | `DeviceRegistry`, `new_registry`, `register`, `get_device`, `remove_device`, `list_ids`, `heartbeat`, `is_online`, `set_desired`, `report_state`, `shadow_delta`, `record_telemetry`, `validate_command`, `validate_ota_manifest`, `device_snapshot`, `export_registry_json` |
| `Control` | `PID`, `LowPassFilter`, `ComplementaryFilter`, `new_pid`, `pid_update`, `reset_pid`, `set_pid_integral_limits`, `set_pid_deadband`, `set_pid_deriv_filter`, `new_low_pass`, `low_pass_update`, `new_complementary`, `complementary_update`, `ramp_velocity` |
| `Kinematics` | `Pose2D`, `WheelSpeeds`, `Twist2D`, `DiffDriveConfig`, `Arm2DConfig`, `Arm3DConfig`, `new_diff_drive`, `diff_ik`, `diff_fk`, `integrate_pose`, `integrate_pose_from_wheel_deltas`, `distance_2d`, `bearing_2d`, `arm_2d_fk`, `arm_2d_ik`, `arm_3d_fk`, `arm_3d_ik` |
| `Motion` | `MobileRobot`, `new_mobile_robot`, `set_encoder_feedback`, `update_pose_from_encoders`, `simulate_pose_step`, `stop`, `brake`, `drive_twist`, `move_linear`, `rotate_in_place`, `step_toward` |
| `Sim` | `World2D`, `SimArm2D`, `new_world_2d`, `add_obstacle`, `raycast_distance_m`, `step_robot_world`, `new_sim_arm_2d`, `arm_set_joint_target`, `arm_move_to_xy`, `arm_step`, `arm_end_effector` |
| `Diagnostics` | `board_matrix`, `discover`, `self_test`, `report_json` |
| `Robotics` | `version`, `name`, `capabilities`, `boards`, `sim_device`, `default_safety`, `diagnose` |

## Units, clocks, and support boundaries

- Angular fields and arguments ending in `radps` are **radians per second**;
  wheel and body angular quantities are not revolutions per second.
  `integrate_pose_from_wheel_deltas` accepts measured wheel-angle deltas in
  radians. `Motion.update_pose_from_encoders` is the measured-delta entry point;
  `Motion.simulate_pose_step` is explicitly simulation-only. Real encoder
  sampling/driver support is still planned.
- IoT `last_seen_ms`, heartbeat, and staleness arguments use monotonic
  milliseconds (`Core.monotonic_ms()`), not wall-clock milliseconds.
- `Iot.validate_ota_manifest` validates structure only and returns
  `signature_verified: false`; it does not verify signatures or flash firmware.
- Decoded and simulated MQTT PUBLISH maps contain `payload_bytes` and
  `payload_hex`, plus `payload_utf8`. Use `Mqtt.publish_bytes` for arbitrary
  payload bytes and the byte/hex fields for non-UTF-8 received payloads.
- `Hal.connect_bridge` is the native host TCP bridge client. The companion
  serial sketches have no host sketch-to-RPC adapter; raw `Bus.uart_*` I/O is
  not a replacement for one.

Check generated signatures or validate any `.por` file with `por doc src/` and
`por check`.
