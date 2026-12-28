# Hardware Integration Guide

## 1. Running on Raspberry Pi / Linux SBC (Host Bridge Mode)

Enable kernel interfaces (on Raspberry Pi OS):
```sh
sudo raspi-config nonint do_i2c 0
sudo raspi-config nonint do_spi 0
# Optional: enable PWM overlay in /boot/firmware/config.txt (dtoverlay=pwm-2chan)
```

Grant non-root permissions via standard Linux groups (log out & back in):
```sh
sudo usermod -aG gpio,i2c,spi,dialout "$USER"
```

Build and launch `pooria-hw-bridge` bound strictly to localhost with a token,
hard PWM cap, and watchdog timeout:
```sh
make bridge
export BRIDGE_TOKEN="$(head -c 24 /dev/urandom | base64)"
./pooria-hw-bridge \
  --host 127.0.0.1 \
  --port 8765 \
  --token "$BRIDGE_TOKEN" \
  --max-duty 0.75 \
  --watchdog-ms 500 \
  --gpiochip /dev/gpiochip0 \
  --pwmchip /sys/class/pwm/pwmchip0
```

Run your POORIA program against the bridge:
```sh
BRIDGE_PORT=8765 BRIDGE_TOKEN="$BRIDGE_TOKEN" por run examples/05_host_bridge_demo.pooria
```

## 2. Arduino Uno R3 & ESP32 DevKit v1 (Companion Firmware)

POORIA 0.1.0 does not compile to AVR/Xtensa/RISC-V bare metal. Flash the
companion C++ sketches in `firmware/` using the open-source `arduino-cli`:

```sh
arduino-cli compile --fqbn arduino:avr:uno firmware/arduino_uno_bridge
arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:uno firmware/arduino_uno_bridge
```

Then open the serial port via `pooria-hw-bridge` (`Bus.uart_open(dev, "/dev/ttyACM0", 115200)`)
and exchange POORIA Robotics JSON-lines RPC v1 commands.

## 3. Real MQTT Broker (Mosquitto, Open-Source)

Install open-source Eclipse Mosquitto locally:
```sh
sudo apt install mosquitto
mosquitto -p 1883
```

Connect from stock `por` using `Mqtt.new_bridge_client(hal, "127.0.0.1", 1883, "bot-1", 60)`.
The bridge relays raw binary MQTT 3.1.1 packets as hex over JSON-lines, avoiding
stock POORIA's UTF-8 restriction on `Binary.bytes_str`.

## 4. Optional In-Process Native Runtime (`por-robotics`)

If you prefer calling POSIX `termios` serial or raw-hex TCP without running a
separate bridge daemon, build an isolated patched runtime (mirrors
`xpoorib/pooria-db`):

```sh
bash integration/build.sh /path/to/pooria-language
./build/por-robotics run your_program.pooria
```

This leaves your upstream `pooria-language` checkout completely untouched.
