# Security Policy

## Threat Model & Mitigations

| Attack Surface | Risk | Mitigation Implemented |
| -------------- | ---- | ---------------------- |
| **Pi Diagnostic HTTP HUD (`:8080`)** | Unauthorized LAN access to camera feed or denial-of-service | Binds to `127.0.0.1` by default; optional `--hud-token` (`HUD_TOKEN`) checked via `hmac.compare_digest`; per-IP concurrent connection cap (`4` max, `429` above limit); `5.0 s` socket timeout; **zero motor-control endpoints**. |
| **USB Serial Protocol (`115200` baud)** | Malformed commands, out-of-range PWM, stale commands if Pi hangs | Arduino `robot_slave.ino` enforces strict `parseStrictLong`, `±175` motor safety cap, `1..500 ms` pulse watchdog, overflow flush (`ERR,OVERFLOW`), and latched fault states (`FAULT_OBSTACLE`, `FAULT_SENSOR`, `FAULT_ESTOP`). |
| **Physical Safety / Sensor Tampering** | Unplugged HC-SR04 failing open | Missing echoes (`pulseIn == 0`) return `-1`; `3` consecutive `-1` readings latch `FAULT_SENSOR` and halt motors until explicit `R` reset passes a healthy ping. |
| **CLI & Config Injection** | Arbitrary device paths or out-of-range ports | `validate_camera_source` and `validate_serial_port` enforce strict device/extension patterns and port bounds. |
| **Supply Chain & Secrets** | Vulnerable packages or committed tokens | Upper-bounded pins in `pi/requirements.txt`, `pi/requirements-dev.txt`, weekly Dependabot updates, `bandit`, `pip-audit`, and secret scanning in CI. |

## Reporting a Vulnerability

Please open a private security advisory or contact `priyanrajj@gmail.com` directly with reproduction details.
