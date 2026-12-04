# Benchmarks & Verification Methodology

This document clearly separates **synthetic compute-budget benchmarks** from **automated firmware/protocol tests** and **pending physical robot measurements**.

> **Important Honesty Note:** Synthetic image benchmarks measure CPU processing speed on `320×240` frames. On the physical robot, real-world loop throughput is bounded by the **Logitech C270 USB webcam (`~30 FPS`, `33.3 ms/frame`)**, `115200`-baud serial round-trips, and BO gearmotor mechanical inertia—not the synthetic compute ceiling.

---

## 1. Synthetic Vision Compute Budget (`tests/benchmark.py --iterations 200`)

| Stage | WSL Ubuntu (`cv2 4.5.4`) | Windows (`cv2 5.1.0`) | Share of 30 FPS (`33.3 ms`) Camera Budget |
| ----- | ------------------------ | --------------------- | ----------------------------------------- |
| HSV Mask + Connected-Component Centroid (`find_tape`) | `~0.48–0.69 ms` | `~0.48 ms` | `< 2.1%` |
| MJPEG HUD Composite + JPEG Encode (`render`) | `~0.66–0.69 ms` | `~0.66 ms` | `< 2.1%` |
| Combined Vision + HUD Compute | `~1.14–1.38 ms` | `~1.14 ms` | **`< 4.2%`** (leaves `> 95%` margin on 30 FPS capture) |

*Note: Earlier docs listed `0.438 ms` / `0.419 ms` on an earlier `500`-iteration run prior to adding `connectedComponentsWithStats` filtering. All values represent synthetic host compute latency and vary slightly across runs.*

---

## 2. Automated Verification Matrix (What Is Proven vs. Pending Hardware)

| Test Layer | Method & Scope | Current Status |
| ---------- | -------------- | -------------- |
| **1. Arduino C++ Firmware Safety Tests** (`tests/test_arduino_firmware.cpp`) | Compiled with `g++ -std=c++17 -Wall -Wextra -Werror` against mocked `millis`/`pulseIn`/`Serial` | **7/7 scenarios passing** (`pulseIn == 0` fail-safe `-1`, latched `FAULT_OBSTACLE`/`FAULT_SENSOR`/`FAULT_ESTOP`, explicit `R` reset, `500 ms` watchdog, `MAX_PWM_ABS = 175` cap, malformed command rejection) |
| **2. Firmware Static Analysis** (`cppcheck`) | `--enable=warning,performance,portability` on both `.ino` files | **0 warnings / 0 errors** |
| **3. Python Unit Tests** (`tests/test_green_go.py`) | Vision, reflection rejection, PID anti-windup, PWM slew-rate limiting, `step_fsm`, HTTP Bearer auth/`404`, serial disconnect handling | **9/9 passing** (Windows & WSL) |
| **4. Serial Protocol Integration Test** (Linux PTY) | `green_go.py` over a raw non-echoing Linux PTY serial emulator + live HTTP MJPEG camera stream | **Passing** (`P→PONG`, `D`, `M`, `NUDGE`, `OBSTACLE 12 cm`, `NO GREEN`, `/stream`) |
| **5. Physical Robot Floor-Track Validation** | Physical Pi 4 + C270 + Arduino Uno + 4WD chassis on physical green tape track | **Pending live track benchmark recording** (actual camera FPS, end-to-end latency, stopping distance, battery endurance) |

---

## Reproduce Locally

```bash
cppcheck --enable=warning,performance,portability --language=c++ arduino/robot_slave/robot_slave.ino arduino/motor_test/motor_test.ino
g++ -std=c++17 -Wall -Wextra -Werror tests/test_arduino_firmware.cpp -o /tmp/fw_test && /tmp/fw_test
python3 -m unittest discover -s tests -v
python3 tests/benchmark.py --iterations 200
```
