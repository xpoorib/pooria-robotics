# Security & Hardware Safety Policy

## Threat Model

POORIA Robotics bridges software commands to **physical actuators** (motors,
servos, steppers) and **host OS device nodes** (`/dev/tty*`, `/dev/i2c-*`,
`/dev/spidev*`, `/dev/gpiochip*`, `/sys/class/pwm/*`). Both software bugs and
unauthorized network messages can cause physical harm or hardware damage.

## Enforced Security & Safety Controls

| Property | Where Enforced | Verified By |
|---|---|---|
| Localhost-only default bind (`127.0.0.1`) | `native/pooria_hw_bridge.c` | Default CLI args & integration suite |
| Constant-time bearer token check (`--token`) | `ct_token_eq()` in bridge | `test_bridge_unit.c`, `integration_bridge.py` |
| Device path allowlist & traversal rejection | `Core.safe_device_path()` + `validate_dev_path()` | Rejects `..`, spaces, `;`, non-device prefixes |
| Zero shell execution (`system`/`popen` banned) | Entire repo | Source audit; all OS calls use direct syscalls |
| Strict JSON parser (64 KiB line cap, depth 32, rejects embedded NUL) | `native/pooria_hw_bridge.c` | `test_bridge_unit.c` under ASan/UBSan |
| Hard PWM/motor duty cap (`--max-duty`, default `0.85`) | SDK `Safety`, `Pwm`, C bridge, firmware | `unit_core_safety_test.por`, `integration_bridge.py` |
| Latched emergency stop + explicit `confirm=true` reset | SDK `Safety`, C bridge, and sketch PWM subset | `unit_core_safety_test.por`, `test_bridge_unit.c`; firmware untested on hardware |
| Watchdog auto E-stop on idle or disconnect | SDK `Safety`, C bridge, and sketch software watchdog | `integration_bridge.py` (`test_watchdog_auto_estop`); firmware untested on hardware |
| Empty OTA signature rejection and structural manifest checks | `Iot.validate_ota_manifest()` | `unit_mqtt_iot_comms_test.por`; no signature verification |
| No hardcoded credentials or paid cloud APIs | Entire repo | All tokens/keys injected via env/CLI |

## Explicit Non-Claims

- **No built-in TLS** on the bridge RPC socket or stock `por` `Mqtt.por`:
  keep `pooria-hw-bridge` bound to `127.0.0.1` or tunnel over SSH / WireGuard /
  `stunnel` on untrusted networks.
- **No cryptographic OTA signature verifier**: `Iot.validate_ota_manifest()`
  checks presence/shape of SHA-256 and signature fields only; real flashing
  must verify Ed25519/ECDSA signatures with an OS-audited tool.
- **Not safety-rated (no SIL/PL/ISO 13849 certification)**: always fit a
  **physical hardware E-stop switch** that cuts actuator power independently of
  software.

## Reporting Issues

Report security or physical-safety vulnerabilities privately via GitHub
Security Advisories on `xpoorib/pooria-robotics`.
