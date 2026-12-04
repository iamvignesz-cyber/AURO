# Verification & Audit Check Log (`CHECKS.md`)

All checks below were executed directly against the repository prior to submission. Hardware/track benchmarks on the physical Raspberry Pi 4 remain marked **TO BE MEASURED ON PI 4**.

---

## 1. Python Quality, Typing & Security (`ruff`, `mypy`, `bandit`, `pip-audit`)

- **`ruff check pi tests`**: `All checks passed!` (exit `0`)
- **`mypy pi` (`strict = true`)**: `Success: no issues found in 8 source files` (exit `0`)
- **`bandit -r pi -c pyproject.toml`**: `965` lines scanned, **`No issues identified`** (`0` High / `0` Medium / `0` Low, exit `0`)
- **`pip-audit -r pi/requirements.txt`**: **`No known vulnerabilities found`** (exit `0`)

---

## 2. Automated Unit & Property-Fuzz Tests (`pytest` + `hypothesis`)

```text
pytest --cov=pi/robot --cov-report=term-missing --cov-fail-under=90
13 passed in 4.14s
TOTAL: 691 statements, 68 missed -> 90.16% coverage (Required >= 90% reached)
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
VISION_ROI_MS: p50=0.934 | p95=2.900 | p99=11.972 | mean=1.621
HUD_JPEG_MS:   p50=1.116 | p95=3.123 | p99=16.072 | mean=1.992
BUDGET_SHARE_AT_30FPS: 10.84% of 33.33 ms frame budget
OFFSET_SWEEP: detected=True | modes_exact=True | max_centroid_err=0.00 px
```

- **Pi 4 Measured Hardware Metrics (`./scripts/bench_pi.sh`)**: **TO BE MEASURED ON PI 4** (actual USB webcam capture FPS, capture-to-serial latency, stopping distance, and battery endurance).
- **Web Validation**: `node --check web/app.js` exited `0`; `15` HTML asset refs & all Markdown refs verified (`LINKS_AND_ASSETS_OK`); live Vercel headers verified (`CSP`, `nosniff`, `X-Frame-Options: DENY`, `Referrer-Policy`, `Permissions-Policy: camera=(self)`).
