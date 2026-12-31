# Example 01: LED Control, PWM Breathing, and Debounced Button Input (Simulation)
use "../src/Core.por".
use "../src/Gpio.por".
use "../src/Hal.por".
use "../src/Pwm.por".

print("=== POORIA Robotics: Example 01 - LED Control ===").
let board as HalDevice be Hal.new_sim(Hal.profile_arduino_uno()).
let led as Led be Gpio.new_led(board, 13, false).
let pwm_led as PwmChannel be Pwm.open(board, 9, 490, 0.85).
let btn as Button be Gpio.new_button(board, 2, true, 50).
# 1. Digital blink sequence.
for step from 1 to 4 do
  let on as Bool be Gpio.led_toggle(led).
  print("Blink " + to_text(step) + " -> LED pin 13 = " + to_text(on)).
end
# 2. PWM breathing ramp (clamped automatically at max_duty 0.85).
let duties as List[Any] be [0.0, 0.25, 0.5, 0.75, 1.0, 0.4, 0.0].
for d in duties do
  let raw_d as Num be 0.0.
  if d == 0.25 then
    set raw_d to 0.25.
  else if d == 0.5 then
    set raw_d to 0.5.
  else if d == 0.75 then
    set raw_d to 0.75.
  else if d == 1.0 then
    set raw_d to 1.0.
  else if d == 0.4 then
    set raw_d to 0.4.
  end
  let applied as Num be Pwm.set_duty(pwm_led, raw_d).
  print("PWM pin 9 requested=" + to_text(raw_d) + " applied=" + to_text(applied)).
end
# 3. Active-low push button with software debounce.
Gpio.sim_set_input(board, 2, false).
let p1 as Bool be Gpio.button_pressed(btn, btn.last_change_ms + 10).
let p2 as Bool be Gpio.button_pressed(btn, btn.last_change_ms + 100).
print("Button pressed (before debounce)=" + to_text(p1) + " (after debounce)=" + to_text(p2)).
# 4. Safe shutdown.
Pwm.stop(pwm_led).
Gpio.led_off(led).
print("Edge count on LED pin 13: " + to_text(Gpio.edge_count(board, 13))).
print("Done.").
