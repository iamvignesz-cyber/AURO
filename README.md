# Meta Monkey — 4WD Green Line Following Robot

[![CI](https://github.com/iamvignesz-cyber/AURO/actions/workflows/ci.yml/badge.svg)](https://github.com/iamvignesz-cyber/AURO/actions/workflows/ci.yml)
[![CodeQL](https://github.com/iamvignesz-cyber/AURO/actions/workflows/codeql.yml/badge.svg)](https://github.com/iamvignesz-cyber/AURO/actions/workflows/codeql.yml)
[![Coverage gate](https://img.shields.io/badge/coverage_gate-%E2%89%A590%25-brightgreen)](CHECKS.md)
[![License: MIT](https://img.shields.io/badge/License-MIT-emerald.svg)](LICENSE)

> Built for **VIT — Clash of Commits (Major League Hacking / IEEE RAS)**  
> **Interactive Simulator & Video Showcase (Client-Side Simulation — Not Physical Hardware Control):** https://meta-monkey-4wd-robot.vercel.app  
> **Cloud Run URL:** `TO BE DEPLOYED via gcloud run deploy --source web` (see [DEPLOY.md](DEPLOY.md))  
> **Narrated Demo Video (H.264 + AAC + WebVTT Captions):** https://meta-monkey-4wd-robot.vercel.app/demo.mp4

![Full assembled 4WD robot hardware — chassis, Logitech C270 webcam, L298N driver, 3S 18650 battery, Raspberry Pi 4, Arduino Uno, HC-SR04, and green tape](docs/images/assembled-hardware.jpg)

---

## Problem Statement → Engineering Solution

| Problem | How Meta Monkey Solves It |
| ------- | ------------------------- |
| **Bottom IR sensor arrays fail on colored floor tape** and glossy indoor glare, and cannot preview upcoming curves. | Front-mounted **Logitech C270 USB webcam** on a **Raspberry Pi 4** running OpenCV HSV thresholding + **connected-component dual-band tracking** (`near y=170..240` + `far y=90..170`) with `v4l2-ctl` manual exposure lock. |
| **Motor brownouts & runaway risk** when high-level Python/Linux stalls or an ultrasonic sensor unplugs. | **Split-compute architecture**: isolated `5 V` Pi rail + `3S 18650` motor rail with common `GND`; **Arduino Uno** enforces a **`500 ms` pulse watchdog**, **fail-safe `-1` ultrasonic timeout**, and **latched emergency stop** requiring explicit `R` reset. |
| **Stray reflections & motor gear shock** during differential turns. | Connected-component largest-blob centroid filtering (rejects spurious reflections), configurable **PID steering** (`pi/config.json`), and **PWM slew-rate limiting** capped at `MAX_PWM = 175` for `6 V` BO motors. |

---

## Safety Architecture & Fail-Safes

1. **Ultrasonic Fail-Safe (`arduino/robot_slave/robot_slave.ino`)**: Missing echoes (`pulseIn == 0`) or out-of-range readings (`> 400 cm`) return `-1`, **never** a clear distance. Three consecutive `-1` reads latch `FAULT_SENSOR` and halt all motors.
2. **True Latched Obstacle & E-Stop Lockout**: Two consecutive pings `< 20 cm` latch `FAULT_OBSTACLE`; `E` latches `FAULT_ESTOP`. Once latched, the Arduino **rejects all `M` commands (`ERR,LATCHED`)** even if the obstacle moves away, until an explicit **`R`** reset succeeds *and* a fresh ping reads `>= 20 cm`.
3. **500 ms Communication Watchdog**: Every `M` pulse duration is clamped to `1..500 ms`. If the Pi hangs or disconnects, motors stop automatically within `0.5 s`.
4. **Serial Disconnect & Camera Stall Protection (`pi/green_go.py`)**: Disconnected USB serial (`SERIAL_DISCONNECTED`) or stale camera frames (`> 0.5 s`) immediately halt motion.
5. **Localhost-Default Read-Only Diagnostics (Fail-Closed)**: The `:8080` MJPEG/JSON HUD binds to **`127.0.0.1` by default**, exposes **zero motor-control endpoints**, rejects non-local `Host` headers when no token is set, requires `--hud-token` (or `HUD_TOKEN`) and **fails closed** on non-loopback `--host` binding without a token, and enforces strict CSP (`style-src 'self'`).
6. **Power & Battery Safety Note**: The `3S 18650` pack (`11.1 V` nominal, `12.6 V` charged) feeds the L298N (`~2 V` drop). `MAX_PWM_ABS = 175` (~68% duty) caps effective RMS motor voltage within safe `6 V` BO gearmotor limits; **always use a protected 3S BMS / inline fuse** on the battery pack.

---

## Hardware Build & Documentation

- [**Complete A-to-Z Hardware Engineering Guide**](docs/HARDWARE_A_TO_Z.md) — BOM, dual-rail power schematic, Arduino `D5..D12` pinout, 4WD parallel motor wiring, and calibration steps.
- [**Innovation, Novelty & Brutally Honest Comparison**](docs/NOVELTY_AND_COMPARISON.md) — Comparison vs. IR arrays, buried wires, and LiDAR ROS bots, plus 6 real-world deployments with engineering limits.
- [**Benchmarks & Verification Methodology**](docs/BENCHMARKS.md) — Synthetic compute budget vs. real `30 FPS` camera ceiling, C++ firmware tests, Python unit tests, closed-loop firmware tests, and pending physical track checks.
- [**Requirement Traceability**](docs/TRACEABILITY.md) — each problem and safety requirement mapped to code and tests.
- [**Changelog**](CHANGELOG.md)
- [**Security Policy**](SECURITY.md) | [**Deployment Guide**](DEPLOY.md) | [**Verification Log**](CHECKS.md) | [**Troubleshooting & Contributing**](CONTRIBUTING.md)

| Top Deck & Wiring | Front Clearance & Standoffs | Underside Bay | Dual BO Motors |
| :---: | :---: | :---: | :---: |
| ![4WD chassis top view](docs/images/chassis-top.jpg) | ![4WD chassis front view](docs/images/chassis-front.jpg) | ![4WD chassis underside](docs/images/chassis-underside.jpg) | ![Side view of yellow BO motors](docs/images/motors-side.jpg) |

---

## Serial Protocol (`115200` baud, `\n`-terminated)

| Command (Pi → Uno) | Response / Behavior |
| ------------------ | ------------------- |
| `P` | `PONG` |
| `M,<left>,<right>,<ms>` | `OK,M,<l>,<r>,<ms>` (clamps `±175` max PWM, `1..500 ms` watchdog; rejects with `ERR,LATCHED` / `ERR,BAD_*` on invalid/faulted state) |
| `S` | `OK,S` — stops all motors immediately |
| `E` | `OK,ESTOP` — latches emergency stop until `R` |
| `R` | `OK,RESET` (if fresh HC-SR04 ping `>= 20 cm`) or `ERR,RESET_BLOCKED` |
| `D` | `D,<cm>,<STATE>` (`STATE`: `OK`, `FAULT_OBSTACLE`, `FAULT_SENSOR`, `FAULT_ESTOP`) |

---

## Setup, Calibration & Run

### 1. Flash & Test Arduino Uno
1. Flash `arduino/motor_test/motor_test.ino` with wheels elevated to verify forward polarity on all 4 BO motors.
2. Flash `arduino/robot_slave/robot_slave.ino` (`115200` baud).

### 2. Install Dependencies & Configure (`pi/config.json`)
```bash
python3 -m venv ~/mlenv
source ~/mlenv/bin/activate
pip install -r pi/requirements.txt
```
Edit `pi/config.json` (or pass `--config`) to tune `green_lo`/`green_hi`, `pid` (`kp`, `ki`, `kd`), `center_offset`, and PWM bounds without touching source code.

### 3. Lock Exposure & Launch
```bash
chmod +x pi/cam_setup.sh
./pi/cam_setup.sh
python3 pi/green_go.py --camera /dev/v4l/by-id/<your-webcam>-video-index0
```
To expose the read-only HUD on your LAN with token authentication:
```bash
HUD_TOKEN="your-secret-token" python3 pi/green_go.py --host 0.0.0.0 --camera 0 --dry-run
```

---

## Web Showcase Deployment (Cloud Run & Vercel)

- **Google Cloud Run (`Dockerfile` included)**:
  ```bash
  gcloud run deploy meta-monkey-demo --source . --platform managed --allow-unauthenticated --port 8080
  ```
- **Vercel Mirror (`vercel.json`)**: Deployed at https://meta-monkey-4wd-robot.vercel.app (serves `web/` with a strict CSP, `nosniff`, `Referrer-Policy`, and a camera-only `Permissions-Policy`).

---

## Automated Tests & Known Limitations

```bash
pip install -r pi/requirements.txt -r pi/requirements-dev.txt

# Firmware: static analysis + host unit tests
cppcheck --enable=warning,performance,portability --error-exitcode=1 --language=c++ arduino/robot_slave/robot_slave.ino arduino/motor_test/motor_test.ino
g++ -std=c++17 -Wall -Wextra -Werror tests/test_arduino_firmware.cpp -o /tmp/fw_test && /tmp/fw_test

# Python: unit, regression, property, parity and Pi <-> firmware closed-loop tests
pytest --cov=pi/robot --cov-fail-under=90

# Browser simulator logic (Node 22)
node --test tests/test_sim_core.mjs

# Synthetic compute benchmark
python3 tests/benchmark.py --iterations 200
```

**Known Limitations (Honest Scope):**
- A single forward HC-SR04 cannot detect low obstacles below its beam or side collisions during pivots.
- Stop-and-pivot `RECENTRE` recovery prioritizes deterministic alignment over high-speed racing smoothness.
- Physical Pi 4 floor-track runs (measured camera FPS under load, stopping distance, and battery runtime) remain to be recorded on the competition arena surface.
