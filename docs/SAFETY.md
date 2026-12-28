# Safety Guide

## Defense in Depth

1. **Physical layer (required on real robots):** inline latching E-stop switch
   on motor/servo supply (`VM`), fuse/polyfuse sized to wiring, wheels lifted
   off the bench for first software tests.
2. **Firmware / Bridge layer:**
   - `--max-duty` hard clamp (default `0.85`).
   - `--watchdog-ms` auto E-stop on client stall or TCP disconnect.
   - `estop` forces PWM duty to `0` and lowers registered GPIO outputs.
3. **POORIA SDK layer (`Safety.pooria`):**
   - `SafetyLimits`: max motor speed, max accel/slew rate, max current, servo
     angle bounds, max linear/angular robot velocity, watchdog timeout.
   - **Latched E-stop:** once triggered (button, collision, watchdog, or
     overcurrent), all `assert_motion_allowed` calls raise `[estop]` and motor
     commands return `0.0`.
   - **Explicit reset:** `Safety.reset_estop(guard, true, "operator note")`
     refuses to clear without both `confirm=true` and a non-empty note.
   - **Finite-value validation:** rejects `NaN` and `±Inf` before touching
     actuators.

## Physical Bench Checklist

- [ ] Motor/servo power supply disconnected during initial wiring & flashing.
- [ ] Common ground verified with multimeter between logic and motor supply.
- [ ] Logic voltage levels checked (3.3V max on Raspberry Pi & ESP32 GPIOs).
- [ ] Wheels elevated / arm workspace clear before clearing E-stop.
- [ ] `Safety.strict_limits(...)` and bridge `--watchdog-ms` enabled.
- [ ] Physical E-stop switch tested once under no-load power.
