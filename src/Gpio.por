# GPIO module: digital I/O, debounce, LED/button helpers, and analog ADC/DAC.
use Collections.
use Conversion.
use Math.
use "Core.por".
use "Hal.por".

fix MODE_INPUT be "input".
fix MODE_INPUT_PULLUP be "input_pullup".
fix MODE_INPUT_PULLDOWN be "input_pulldown".
fix MODE_OUTPUT be "output".
fix LOW be false.
fix HIGH be true.

type Led { dev as HalDevice, pin as Int, active_low as Bool, state as Bool }

type Button { dev as HalDevice, pin as Int, active_low as Bool, debounce_ms as Int, last_stable as Bool, last_change_ms as Int, candidate as Bool, candidate_valid as Bool }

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
  Core.require_pin(pin, dev.profile.max_gpio_pin).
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
  Core.require_pin(pin, dev.profile.max_gpio_pin).
  Hal.require_capability(dev, "gpio_edge_count").
  if Hal.is_sim(dev) then
    let k as Text be to_text(pin).
    if Collections.has(dev.sim_edge_count, k) then
      return Conversion.expect_int(dev.sim_edge_count[k]).
    end
    return 0.
  end
  return Conversion.expect_int(Hal.rpc_call(dev, "gpio.edge_count", { "pin": pin })).
end

# Analog input (normalized 0.0 .. 1.0).
function analog_read_norm(dev as HalDevice, pin as Int) as Num
  Core.require_pin(pin, dev.profile.max_gpio_pin).
  if dev.profile.adc_bits <= 0 or pin < dev.profile.adc_min_pin or pin > dev.profile.adc_max_pin then
    Core.raise_robotics(Core.ERR_UNSUPPORTED, dev.profile.name + " has no ADC on pin " + to_text(pin) + "; attach a supported external ADC").
  end
  Hal.require_capability(dev, "adc").
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "adc:" + to_text(pin)).
    let k as Text be to_text(pin).
    if Collections.has(dev.sim_analog_in, k) then
      return Core.clamp_num(Conversion.expect_num(dev.sim_analog_in[k]), 0.0, 1.0).
    end
    return 0.0.
  end
  let res as Any be Hal.rpc_call(dev, "analog.read", { "pin": pin }).
  let value as Num be Core.require_finite(Conversion.expect_num(res), "ADC reading").
  if value < 0.0 or value > 1.0 then
    Core.raise_robotics(Core.ERR_PROTOCOL, "bridge returned ADC value outside 0..1").
  end
  return value.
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
  if not dev.profile.has_dac or pin < dev.profile.dac_min_pin or pin > dev.profile.dac_max_pin then
    Core.raise_robotics(Core.ERR_UNSUPPORTED, dev.profile.name + " has no DAC on pin " + to_text(pin)).
  end
  Hal.require_capability(dev, "dac").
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
  Core.require_pin(pin, dev.profile.max_gpio_pin).
  Core.require_finite(norm_value, "simulated analog input").
  if dev.profile.adc_bits <= 0 or pin < dev.profile.adc_min_pin or pin > dev.profile.adc_max_pin then
    Core.raise_robotics(Core.ERR_UNSUPPORTED, "simulated ADC pin is outside the board profile").
  end
  if norm_value < 0.0 or norm_value > 1.0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "simulated analog input must be in 0..1").
  end
  set dev.sim_analog_in[to_text(pin)] to norm_value.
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
  if debounce_ms < 0 or debounce_ms > 60000 then
    Core.raise_robotics(Core.ERR_VALIDATION, "button debounce_ms must be 0..60000").
  end
  if active_low then
    set_mode(dev, pin, MODE_INPUT_PULLUP).
  else
    set_mode(dev, pin, MODE_INPUT_PULLDOWN).
  end
  let initial_raw as Bool be digital_read(dev, pin).
  let initial_logical as Bool be initial_raw.
  if active_low then
    set initial_logical to not initial_raw.
  end
  return Button { dev: dev, pin: pin, active_low: active_low, debounce_ms: debounce_ms, last_stable: initial_logical, last_change_ms: Core.monotonic_ms(), candidate: initial_logical, candidate_valid: false }.
end

# now_ms must come from Core.monotonic_ms(), not the wall clock. A new raw
# transition starts a fresh debounce interval; bounce cannot extend an already
# accepted state or be accepted merely because the old timestamp is old.
function button_pressed(btn as Button, now_ms as Int) as Bool
  let raw as Bool be digital_read(btn.dev, btn.pin).
  let logical as Bool be raw.
  if btn.active_low then
    set logical to not raw.
  end
  if now_ms < btn.last_change_ms then
    set btn.last_change_ms to now_ms.
    set btn.candidate to logical.
    set btn.candidate_valid to true.
    return btn.last_stable.
  end
  if not btn.candidate_valid or logical != btn.candidate then
    set btn.candidate to logical.
    set btn.candidate_valid to true.
    set btn.last_change_ms to now_ms.
    return btn.last_stable.
  end
  if logical == btn.last_stable then
    set btn.candidate_valid to false.
    return btn.last_stable.
  end
  if now_ms - btn.last_change_ms >= btn.debounce_ms then
    set btn.last_stable to logical.
    set btn.candidate_valid to false.
    set btn.last_change_ms to now_ms.
  end
  return btn.last_stable.
end
