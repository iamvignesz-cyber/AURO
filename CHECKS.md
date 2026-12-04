# Verification & Audit Check Log (`CHECKS.md`)

All checks below were executed directly against the repository prior to submission. Hardware/track benchmarks on the physical Raspberry Pi 4 remain marked **TO BE MEASURED ON PI 4**.

---

## 1. Python Quality, Typing & Security (`ruff`, `mypy`, `bandit`, `pip-audit`)

- **`ruff check pi tests`**: `All checks passed!` (exit `0`)
- **`mypy pi` (`strict = true`, Python 3.10 / 3.11 / 3.13)**: `Success: no issues found in 8 source files` (exit `0`)
- **`bandit -r pi -c pyproject.toml`**: `1,030` lines scanned, **`No issues identified`** (`0` High / `0` Medium / `0` Low, exit `0`)
- **`pip-audit -r pi/requirements.txt --strict`**: **`No known vulnerabilities found`** (enforced across Python 3.10, 3.11, and 3.12 in CI)

---

## 2. Automated Unit & Property-Fuzz Tests (`pytest` + `hypothesis`)

```text
pytest --cov=pi/robot --cov-report=term-missing --cov-fail-under=90
15 passed in 2.68s
TOTAL: 738 statements, 53 missed -> 92.82% (93% rounded) coverage (Required >= 90% reached)
```

---

## 3. Arduino C++ Firmware Static Analysis & Unit Tests (`cppcheck` + `g++`)

```text
cppcheck --enable=warning,performance,portability --error-exitcode=1 --language=c++ arduino/robot_slave/robot_slave.ino arduino/motor_test/motor_test.ino
-> 0 warnings, 0 errors

g++ -std=c++17 -Wall -Wextra -Werror tests/test_arduino_firmware.cpp -o /tmp/fw_test && /tmp/fw_test
-> ARDUINO_FIRMWARE_CPP_TESTS_PASS (7/7 scenarios)
```

---

## 4. Serial Protocol Integration Test (Linux PTY + HTTP MJPEG)

```text
2026-12-05 00:22:03,664 [INFO] robot.main: NO GREEN - STOPPED  dist=85cm
2026-12-05 00:22:03,675 [INFO] robot.main: ON TAPE - FORWARD error=+0  dist=85cm
2026-12-05 00:22:03,712 [INFO] robot.main: OFF CENTRE error=+80 - STOP  dist=85cm
2026-12-05 00:22:03,754 [INFO] robot.main: NUDGE error=+80 right  dist=85cm
2026-12-05 00:22:04,226 [INFO] robot.main: CENTRED error=+0 - RESUMING  dist=85cm
2026-12-05 00:22:04,238 [INFO] robot.main: ON TAPE - FORWARD error=+0  dist=85cm
2026-12-05 00:22:04,345 [INFO] robot.main: ARDUINO FAULT_OBSTACLE - LATCHED STOP  dist=12cm
2026-12-05 00:22:04,471 [INFO] robot.main: NO GREEN - STOPPED  dist=85cm
CMD_COUNTS: {'P': 1, 'D': 8, 'S': 25, 'M_forward': 2, 'M_nudge': 1, 'M_all': ['M,130,130,200', 'M,130,-130,99', 'M,150,0,200', 'M,150,130,200', 'M,150,150,200']}
HUD_HTML_OK: True | HUD_JPG_OK: True | HUD_JSON_OK: True | E2E_PTY_PASS
```

---

## 5. Synthetic Compute Benchmark vs. Physical Pi 4 Hardware

```text
SYNTHETIC_COMPUTE_BENCHMARK (iterations=400, host=Windows Python 3.13.7)
VISION_ROI_MS: p50=0.401 | p95=0.503 | p99=0.648 | mean=0.413
HUD_JPEG_MS:   p50=0.497 | p95=0.594 | p99=0.668 | mean=0.508
BUDGET_SHARE_AT_30FPS: 2.76% of 33.33 ms frame budget
OFFSET_SWEEP: detected=True | modes_exact=True | max_centroid_err=0.00 px
```

- **Pi 4 Measured Hardware Metrics (`./scripts/bench_pi.sh`)**: **TO BE MEASURED ON PI 4** (actual USB webcam capture FPS, capture-to-serial latency, stopping distance, and battery endurance).
- **Web Validation**: `node --check web/app.js` exited `0`; `15` HTML asset refs & all Markdown refs verified (`LINKS_AND_ASSETS_OK`); zero inline `style=` attributes (`0`); strict CSP (`style-src 'self'`, `script-src 'self'`, `form-action 'none'`), HSTS, COOP, CORP, `nosniff`, `X-Frame-Options: DENY`, `Referrer-Policy`, and `Permissions-Policy: camera=(self)` verified live.
