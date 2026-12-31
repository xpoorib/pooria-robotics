# PWM module: frequency, normalized duty cycle (0.0..1.0), and microsecond pulse control.
use Collections.
use Conversion.
use "Core.por".
use "Hal.por".

type PwmChannel { dev as HalDevice, pin as Int, freq_hz as Int, duty as Num, max_duty as Num, enabled as Bool }

function open(dev as HalDevice, pin as Int, freq_hz as Int, max_duty as Num) as PwmChannel
  Core.require_pin(pin, dev.profile.max_gpio_pin).
  if freq_hz < 1 or freq_hz > dev.profile.pwm_max_hz then
    Core.raise_robotics(Core.ERR_VALIDATION, "PWM freq_hz " + to_text(freq_hz) + " outside 1.." + to_text(dev.profile.pwm_max_hz)).
  end
  if not Core.is_finite(max_duty) or max_duty <= 0.0 or max_duty > 1.0 then
    Core.raise_robotics(Core.ERR_VALIDATION, "PWM max_duty must be in (0.0, 1.0]").
  end
  let ch be PwmChannel { dev: dev, pin: pin, freq_hz: freq_hz, duty: 0.0, max_duty: max_duty, enabled: true }.
  if Hal.is_sim(dev) then
    Hal.check_fault(dev, "pwm:" + to_text(pin)).
    set dev.sim_pwm_freq[to_text(pin)] to freq_hz.
    set dev.sim_pwm_duty[to_text(pin)] to 0.0.
    return ch.
  end
  Hal.rpc_call(dev, "pwm.open", { "pin": pin, "freq_hz": freq_hz, "max_duty": max_duty }).
  return ch.
end

function set_duty(ch as PwmChannel, duty as Num) as Num
  Core.require_finite(duty, "PWM duty").
  if not ch.enabled then
    return 0.0.
  end
  if not Hal.is_sim(ch.dev) then
    if not ch.dev.connected then
      Core.raise_robotics(Core.ERR_DISCONNECTED, "PWM requires a connected backend").
    end
    Hal.require_capability(ch.dev, "pwm").
  end
  let safe as Num be Core.clamp_num(duty, 0.0, ch.max_duty).
  if Hal.is_sim(ch.dev) then
    Hal.check_fault(ch.dev, "pwm:" + to_text(ch.pin)).
    set ch.dev.sim_pwm_duty[to_text(ch.pin)] to safe.
    set ch.duty to safe.
    return safe.
  end
  let actual as Num be Conversion.expect_num(Hal.rpc_call(ch.dev, "pwm.duty", { "pin": ch.pin, "duty": safe })).
  set ch.duty to actual.
  return actual.
end

function set_pulse_us(ch as PwmChannel, pulse_us as Num) as Num
  Core.require_finite(pulse_us, "pulse_us").
  if ch.freq_hz <= 0 then
    Core.raise_robotics(Core.ERR_CONFIG, "PWM freq_hz must be > 0").
  end
  let period_us as Num be 1000000.0 / Core.i_to_n(ch.freq_hz).
  let duty as Num be pulse_us / period_us.
  return set_duty(ch, duty).
end

function get_duty(ch as PwmChannel) as Num
  if Hal.is_sim(ch.dev) then
    let k as Text be to_text(ch.pin).
    if Collections.has(ch.dev.sim_pwm_duty, k) then
      return Conversion.expect_num(ch.dev.sim_pwm_duty[k]).
    end
  end
  return ch.duty.
end

function stop(ch as PwmChannel) as Void
  set ch.duty to 0.0.
  if Hal.is_sim(ch.dev) then
    set ch.dev.sim_pwm_duty[to_text(ch.pin)] to 0.0.
    return.
  end
  Hal.rpc_call(ch.dev, "pwm.duty", { "pin": ch.pin, "duty": 0.0 }).
end

function disable(ch as PwmChannel) as Void
  stop(ch).
  set ch.enabled to false.
end
