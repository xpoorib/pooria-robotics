# GPIO module: digital I/O, debounce, LED/button helpers, and analog ADC/DAC.
use Collections.
use Conversion.
use Math.
use Time.
use "Core".
use "Hal".

fix MODE_INPUT be "input".
fix MODE_INPUT_PULLUP be "input_pullup".
fix MODE_INPUT_PULLDOWN be "input_pulldown".
fix MODE_OUTPUT be "output".
fix LOW be false.
fix HIGH be true.

type Led { dev as HalDevice, pin as Int, active_low as Bool, state as Bool }

type Button { dev as HalDevice, pin as Int, active_low as Bool, debounce_ms as Int, last_stable as Bool, last_change_ms as Int }

function set_mode(dev as HalDevice, pin as Int, mode as Text) as Void
  Core.require_pin(pin, dev.profile.max_gpio_pin).
  if mode != MODE_INPUT and mode != MODE_INPUT_PULLUP and mode != MODE_INPUT_PULLDOWN and mode != MODE_OUTPUT then
    Core.raise_robotics(Core.ERR_VALIDATION, "invalid pin mode: " + mode).
  end
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "gpio:" + to_text(pin)).
    set dev.sim_modes[to_text(pin)] to mode.
    if not Collections.has(dev.sim_digital, to_text(pin)) then
      if mode == MODE_INPUT_PULLUP then
        set dev.sim_digital[to_text(pin)] to true.
      else
        set dev.sim_digital[to_text(pin)] to false.
      end
    end
    return.
  end
  Hal.rpc_call(dev, "gpio.mode", { "pin": pin, "mode": mode }).
end

function digital_write(dev as HalDevice, pin as Int, value as Bool) as Void
  Core.require_pin(pin, dev.profile.max_gpio_pin).
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "gpio:" + to_text(pin)).
    let k as Text be to_text(pin).
    let prev as Bool be false.
    if Collections.has(dev.sim_digital, k) then
      set prev to Conversion.expect_bool(dev.sim_digital[k]).
    end
    set dev.sim_digital[k] to value.
    if prev != value then
      let cnt as Int be 0.
      if Collections.has(dev.sim_edge_count, k) then
        set cnt to Conversion.expect_int(dev.sim_edge_count[k]).
      end
      set dev.sim_edge_count[k] to cnt + 1.
    end
    return.
  end
  Hal.rpc_call(dev, "gpio.write", { "pin": pin, "value": value }).
end

function digital_read(dev as HalDevice, pin as Int) as Bool
  Core.require_pin(pin, dev.profile.max_gpio_pin).
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "gpio:" + to_text(pin)).
    let k as Text be to_text(pin).
    if Collections.has(dev.sim_digital, k) then
      return Conversion.expect_bool(dev.sim_digital[k]).
    end
    return false.
  end
  let res as Any be Hal.rpc_call(dev, "gpio.read", { "pin": pin }).
  return Conversion.expect_bool(res).
end

# Simulation helper to drive an external digital input signal (e.g. button press).
function sim_set_input(dev as HalDevice, pin as Int, value as Bool) as Void
  if not Hal.is_sim(dev) then
    Core.raise_robotics(Core.ERR_UNSUPPORTED, "sim_set_input is only valid on sim backend").
  end
  let k as Text be to_text(pin).
  let prev as Bool be false.
  if Collections.has(dev.sim_digital, k) then
    set prev to Conversion.expect_bool(dev.sim_digital[k]).
  end
  set dev.sim_digital[k] to value.
  if prev != value then
    let cnt as Int be 0.
    if Collections.has(dev.sim_edge_count, k) then
      set cnt to Conversion.expect_int(dev.sim_edge_count[k]).
    end
    set dev.sim_edge_count[k] to cnt + 1.
  end
end

function edge_count(dev as HalDevice, pin as Int) as Int
  let k as Text be to_text(pin).
  if Collections.has(dev.sim_edge_count, k) then
    return Conversion.expect_int(dev.sim_edge_count[k]).
  end
  return 0.
end

# Analog input (normalized 0.0 .. 1.0).
function analog_read_norm(dev as HalDevice, pin as Int) as Num
  Core.require_pin(pin, dev.profile.max_gpio_pin).
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "adc:" + to_text(pin)).
    let k as Text be to_text(pin).
    if Collections.has(dev.sim_analog_in, k) then
      return Core.clamp_num(Conversion.expect_num(dev.sim_analog_in[k]), 0.0, 1.0).
    end
    return 0.0.
  end
  let res as Any be Hal.rpc_call(dev, "analog.read", { "pin": pin }).
  return Core.clamp_num(Conversion.expect_num(res), 0.0, 1.0).
end

function analog_read_voltage(dev as HalDevice, pin as Int) as Num
  return analog_read_norm(dev, pin) * dev.profile.adc_ref_v.
end

function analog_read_raw(dev as HalDevice, pin as Int) as Int
  let bits as Int be dev.profile.adc_bits.
  if bits <= 0 then
    Core.raise_robotics(Core.ERR_UNSUPPORTED, dev.profile.name + " has no onboard ADC; attach an external MCP3008/ADS1115").
  end
  let max_val as Int be Core.shift_left(1, bits) - 1.
  let norm as Num be analog_read_norm(dev, pin).
  return Core.clamp_int(Math.round(norm * Core.i_to_n(max_val)), 0, max_val).
end

# Analog output / DAC (normalized 0.0 .. 1.0).
function analog_write_norm(dev as HalDevice, pin as Int, value as Num) as Void
  Core.require_pin(pin, dev.profile.max_gpio_pin).
  Core.require_finite(value, "analog output").
  let clamped as Num be Core.clamp_num(value, 0.0, 1.0).
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "dac:" + to_text(pin)).
    set dev.sim_analog_out[to_text(pin)] to clamped.
    return.
  end
  Hal.rpc_call(dev, "analog.write", { "pin": pin, "value": clamped }).
end

function sim_set_analog(dev as HalDevice, pin as Int, norm_value as Num) as Void
  if not Hal.is_sim(dev) then
    Core.raise_robotics(Core.ERR_UNSUPPORTED, "sim_set_analog is only valid on sim backend").
  end
  set dev.sim_analog_in[to_text(pin)] to Core.clamp_num(norm_value, 0.0, 1.0).
end

function sim_set_voltage(dev as HalDevice, pin as Int, volts as Num) as Void
  if dev.profile.adc_ref_v <= 0.0 then
    Core.raise_robotics(Core.ERR_CONFIG, "adc_ref_v must be > 0").
  end
  sim_set_analog(dev, pin, volts / dev.profile.adc_ref_v).
end

# LED abstraction.
function led_set(led as Led, on as Bool) as Void
  let physical as Bool be on.
  if led.active_low then
    set physical to not on.
  end
  digital_write(led.dev, led.pin, physical).
  set led.state to on.
end

function led_on(led as Led) as Void
  led_set(led, true).
end

function led_off(led as Led) as Void
  led_set(led, false).
end

function led_toggle(led as Led) as Bool
  led_set(led, not led.state).
  return led.state.
end

function new_led(dev as HalDevice, pin as Int, active_low as Bool) as Led
  set_mode(dev, pin, MODE_OUTPUT).
  let led be Led { dev: dev, pin: pin, active_low: active_low, state: false }.
  led_off(led).
  return led.
end

# Button abstraction with software debounce.
function new_button(dev as HalDevice, pin as Int, active_low as Bool, debounce_ms as Int) as Button
  if active_low then
    set_mode(dev, pin, MODE_INPUT_PULLUP).
  else
    set_mode(dev, pin, MODE_INPUT_PULLDOWN).
  end
  return Button { dev: dev, pin: pin, active_low: active_low, debounce_ms: debounce_ms, last_stable: false, last_change_ms: Time.now() }.
end

function button_pressed(btn as Button, now_ms as Int) as Bool
  let raw as Bool be digital_read(btn.dev, btn.pin).
  let logical as Bool be raw.
  if btn.active_low then
    set logical to not raw.
  end
  if logical != btn.last_stable then
    if now_ms - btn.last_change_ms >= btn.debounce_ms then
      set btn.last_stable to logical.
      set btn.last_change_ms to now_ms.
    end
  end
  return btn.last_stable.
end
