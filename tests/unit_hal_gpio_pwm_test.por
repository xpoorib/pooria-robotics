# Unit tests: HAL, GPIO digital/analog, LED, Button debounce, PWM, fault injection.
use Conversion.
use "../src/Core.por".
use "../src/Gpio.por".
use "../src/Hal.por".
use "../src/Pwm.por".

let uno as HalDevice be Hal.new_sim(Hal.profile_arduino_uno()).
assert(Hal.is_sim(uno), "is_sim").
let p as Map[Any, Any] be Hal.ping(uno).
assert(Core.approx_eq(1.0, 1.0, 0.0) and p["board"] == "arduino-uno", "ping board id").
# Digital I/O + active-high / active-low LED.
let led as Led be Gpio.new_led(uno, 13, false).
assert(not Gpio.digital_read(uno, 13), "led starts off").
Gpio.led_on(led).
assert(Gpio.digital_read(uno, 13), "led on writes HIGH").
Gpio.led_toggle(led).
assert(not Gpio.digital_read(uno, 13), "led toggle off").
assert(Gpio.edge_count(uno, 13) == 2, "edge count tracked 2 transitions").
let led_inv as Led be Gpio.new_led(uno, 12, true).
assert(Gpio.digital_read(uno, 12), "active-low off drives HIGH").
Gpio.led_on(led_inv).
assert(not Gpio.digital_read(uno, 12), "active-low on drives LOW").
# Debounced active-low button.
let btn as Button be Gpio.new_button(uno, 2, true, 40).
Gpio.sim_set_input(uno, 2, false).
assert(not Gpio.button_pressed(btn, btn.last_change_ms + 10), "bounce ignored before 40ms").
assert(Gpio.button_pressed(btn, btn.last_change_ms + 60), "press accepted after 40ms").
# Analog ADC / DAC scaling (Uno 10-bit 5V).
Gpio.sim_set_voltage(uno, 0, 2.5).
assert(Core.approx_eq(Gpio.analog_read_voltage(uno, 0), 2.5, 0.01), "analog voltage").
let raw10 as Int be Gpio.analog_read_raw(uno, 0).
assert(raw10 >= 510 and raw10 <= 513, "10-bit raw midpoint").
let no_uno_dac as Bool be false.
attempt
  Gpio.analog_write_norm(uno, 5, 0.6).
rescue e as Error
  set no_uno_dac to true.
end
assert(no_uno_dac, "Uno has no DAC; unsupported output must fail").
let dac_dev as HalDevice be Hal.new_sim(Hal.profile_sim_generic()).
Gpio.analog_write_norm(dac_dev, 5, 0.6).
assert(Core.approx_eq(Conversion.expect_num(dac_dev.sim_analog_out["5"]), 0.6, 0.0001), "generic simulated DAC output").
# Raspberry Pi has no onboard ADC -> must raise unsupported.
let pi as HalDevice be Hal.new_sim(Hal.profile_raspberry_pi()).
let no_adc as Bool be false.
attempt
  Gpio.analog_read_raw(pi, 4).
rescue e as Error
  set no_adc to true.
end
assert(no_adc, "RPi onboard ADC must raise unsupported").
# PWM frequency, duty clamp, pulse width.
let pwm as PwmChannel be Pwm.open(uno, 9, 50, 0.8).
assert(Core.approx_eq(Pwm.set_duty(pwm, 1.0), 0.8, 0.0001), "pwm duty clamped to max_duty").
assert(Core.approx_eq(Pwm.set_pulse_us(pwm, 1500.0), 0.075, 0.0001), "50Hz 1500us pulse = 7.5%").
Pwm.disable(pwm).
assert(Pwm.get_duty(pwm) == 0.0, "disabled pwm stopped").
# A real-mode channel must not use a backend without a PWM capability.
let guarded as HalDevice be Hal.new_sim(Hal.profile_sim_generic()).
let guarded_pwm as PwmChannel be Pwm.open(guarded, 9, 50, 0.8).
set guarded.backend to "bridge".
set guarded.capabilities to { "pwm": false }.
let missing_pwm_failed as Bool be false.
attempt
  Pwm.set_duty(guarded_pwm, 0.5).
rescue e as Error
  set missing_pwm_failed to true.
end
assert(missing_pwm_failed, "real-mode PWM without capability must fail").
# Fault injection.
Hal.inject_fault(uno, "gpio:7", Core.ERR_HARDWARE, "short circuit").
let caught as Bool be false.
attempt
  Gpio.digital_write(uno, 7, true).
rescue e as Error
  set caught to true.
end
assert(caught, "injected GPIO fault must raise").
Hal.clear_fault(uno, "gpio:7").
Gpio.digital_write(uno, 7, true).
assert(Gpio.digital_read(uno, 7), "cleared fault recovers").
print("unit_hal_gpio_pwm_test: PASS").
