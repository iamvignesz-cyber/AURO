# Security Policy

## Threat Model & Mitigations

| Attack Surface | Risk | Mitigation Implemented |
| -------------- | ---- | ---------------------- |
| **Pi Diagnostic HTTP HUD (`:8080`)** | Unauthorized LAN access to camera feed or denial-of-service | Binds to `127.0.0.1` by default; optional `--hud-token` (`HUD_TOKEN`) checked via `hmac.compare_digest`; per-IP concurrent connection cap (`4` max, `429` above limit); `5.0 s` socket timeout; **zero motor-control endpoints**. |
| **USB Serial Protocol (`115200` baud)** | Malformed commands, out-of-range PWM, stale commands if Pi hangs | Arduino `robot_slave.ino` enforces strict `parseStrictLong`, `±175` motor safety cap, `1..500 ms` pulse watchdog, overflow flush (`ERR,OVERFLOW`), and latched fault states (`FAULT_OBSTACLE`, `FAULT_SENSOR`, `FAULT_ESTOP`). |
| **Physical Safety / Sensor Tampering** | Unplugged HC-SR04 failing open | Missing echoes (`pulseIn == 0`) return `-1`; `3` consecutive `-1` readings latch `FAULT_SENSOR` and halt motors until explicit `R` reset passes a healthy ping. |
| **CLI & Config Injection** | Arbitrary device paths or out-of-range ports | `validate_camera_source` and `validate_serial_port` enforce strict device/extension patterns and port bounds. |
| **Supply Chain** | Vulnerable packages or over-privileged CI | Bounded versions in `pi/requirements.txt`; `bandit`, `pip-audit` and CodeQL in CI; read-only default workflow permissions. Dependabot version-update PRs are switched off (`open-pull-requests-limit: 0`). |
| **DNS rebinding / hostile headers** | A web page reaching the token-less loopback HUD; crashes from non-ASCII credentials | Non-local `Host` headers are refused without a token; credentials are compared as bytes in constant time; the URL token is swapped for an HttpOnly cookie by redirect. |
| **Transport (known limit)** | The HUD speaks plain HTTP, so a LAN eavesdropper can read the token and video | Expose only on trusted networks, or tunnel over SSH. There is no failed-login rate limit: use a long random token. |

## Reporting a Vulnerability

Please open a private security advisory or contact `priyanrajj@gmail.com` directly with reproduction details.
