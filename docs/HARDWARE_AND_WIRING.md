# Hardware Requirements & Wiring Guide

> **Electrical Safety Warning:** Always disconnect power before changing
> wiring. **Never power DC motors or servos directly from microcontroller or
> Raspberry Pi logic pins.** **Raspberry Pi and ESP32 GPIOs are 3.3V-only and
> are NOT 5V-tolerant** — use a voltage divider or logic level shifter on any
> 5V sensor output (such as HC-SR04 ECHO).

## Recommended Educational Kit (Open-Source Hardware)

| Qty | Component | Approx. Spec | Purpose |
|---|---|---|---|
| 1 | Raspberry Pi 4/5 **or** Linux laptop | 64-bit Linux | Runs `por` + `pooria-hw-bridge` |
| 1 | Arduino Uno R3 **or** ESP32 DevKit v1 | 5V AVR / 3.3V Xtensa | Companion MCU firmware |
| 1 | Dual H-bridge driver (TB6612FNG or L298N) | 2x DC motor channel | Drives 2-wheel robot motors |
| 2 | Geared DC motors + wheels + chassis | 6V TT motors | Differential-drive base |
| 2 | SG90 / MG996R servos | 5V external supply | 2-DOF educational arm |
| 1 | MPU-6050 breakout | I2C `0x68`, 3.3V logic | 6-axis IMU |
| 1 | HC-SR04 ultrasonic sensor | 5V VCC | Distance sensor (needs divider on 3.3V!) |
| 1 | TMP36 or DHT22 | Temperature/humidity | Environmental sensing |
| 1 | LED + 220-330 ohm resistor | Indicator | GPIO/PWM test |
| 1 | Momentary push button | Active-low | Debounce input / soft E-stop |
| 1 | **Latching red E-stop mushroom switch** | Inline with motor VM | **Hardware power cutoff** |
| 1 | External 6V/7.4V battery pack + 5V UBEC | >= 2A | Separate motor/servo power |

---

## 1. LED + Active-Low Button (Arduino Uno / Example 01)

```
Arduino D13 ----[ 330 ohm ]----|>|----+---- GND
                               LED    |
Arduino D9  ----[ 330 ohm ]----|>|----+   (PWM brightness)
Arduino D2  ----[ push button ]-------+   (INPUT_PULLUP enabled in software)
```

---

## 2. Sensors: MPU-6050 (I2C), TMP36 (Analog), HC-SR04 (Ultrasonic)

```
ESP32 DevKit v1 (3.3V logic):
  3V3  ------------------------- MPU-6050 VCC
  GND  ------------------------- MPU-6050 GND  (common ground!)
  GPIO21 (SDA) ----------------- MPU-6050 SDA
  GPIO22 (SCL) ----------------- MPU-6050 SCL

  3V3  ------------------------- TMP36 +Vs
  GPIO34 (ADC1_CH6) ------------ TMP36 Vout
  GND  ------------------------- TMP36 GND

  5V (VIN) --------------------- HC-SR04 VCC
  GPIO5  ----------------------- HC-SR04 TRIG
  GPIO18 <---[ 2k ohm ]---+----- HC-SR04 ECHO  (5V -> 3.3V voltage divider!)
                          |
                     [ 1k ohm ]
                          |
                         GND   (WAIT: check ratio! 2k/(1k+2k)*5V = 3.33V ->
                                safer: 1k top + 2k bottom => 2k/(1k+2k)*5V = 3.33V;
                                verify with multimeter <= 3.3V before connecting!)
```

> Double-check the divider formula before connecting ECHO:
> `Vout = Vin * R_bottom / (R_top + R_bottom)`.
> With `R_top = 1 kOhm` (from ECHO to GPIO18) and `R_bottom = 2 kOhm` (from
> GPIO18 to GND), `Vout = 5.0 * 2 / 3 = 3.33 V` (or `R_top = 1.2 kOhm`,
> `R_bottom = 2.0 kOhm` => `3.125 V` with extra safety margin!).

---

## 3. Small 2-Wheel Educational Robot (Raspberry Pi + TB6612FNG)

```
Battery + (6V) ---[ PHYSICAL E-STOP SWITCH ]--- TB6612FNG VM
Battery - (GND) ------------------------------- TB6612FNG GND --- Pi GND (COMMON GND!)

Raspberry Pi 4/5:
  3V3    ---> TB6612FNG VCC & STBY (tie STBY to a GPIO if software standby desired)
  GPIO12 ---> PWMA  (Left Motor PWM)       GPIO5  ---> AIN1   GPIO6  ---> AIN2
  GPIO13 ---> PWMB  (Right Motor PWM)      GPIO23 ---> BIN1   GPIO24 ---> BIN2

TB6612FNG:
  AO1 / AO2 ---> Left DC Motor terminals
  BO1 / BO2 ---> Right DC Motor terminals
```

Add `100 nF` ceramic decoupling capacitors across DC motor terminals to suppress
brush noise. When driving inductive loads from discrete transistors/MOSFETs
instead of an integrated H-bridge IC, always install **flyback diodes** (e.g.,
1N5819 / 1N4007).

---

## 4. 2-DOF Servo Arm (External 5V UBEC Power)

```
Battery (7.4V) ---[ PHYSICAL E-STOP ]--- 5V UBEC (>= 3A) ---> Servo VCC (Red)
UBEC GND ---------------------------------------------------- Servo GND (Brown/Black)
                                                       +----- Board GND (COMMON GND!)
MCU / Pi PWM Pin 1 ---> Shoulder Servo Signal (Orange/Yellow)
MCU / Pi PWM Pin 2 ---> Elbow Servo Signal    (Orange/Yellow)
```

Never draw servo stall current from USB 5V or a Pi 5V header pin — brownouts
will reboot the controller and can corrupt SD cards.
