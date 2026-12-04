# Benchmarks & Verification Report

All automated tests and benchmarks below were executed directly against [`pi/green_go.py`](../pi/green_go.py) and [`pi/cam_setup.sh`](../pi/cam_setup.sh) using [`tests/test_green_go.py`](../tests/test_green_go.py) and [`tests/benchmark.py`](../tests/benchmark.py).

---

## 1. Vision & Live HUD Latency Benchmarks (500 Iterations, 320×240 BGR Frames)

| Stage | WSL Ubuntu (`cv2 4.5.4`) | Windows (`cv2 5.1.0`) | Target Real-Time Budget (`30 FPS = 33.3 ms`) |
| ----- | ------------------------ | --------------------- | -------------------------------------------- |
| **HSV Mask + Dual-Band Centroid (`find_tape`)** | **0.438 ms** mean (`0.385 ms` median, `0.680 ms` p95) → **2,282.0 FPS** | **1.108 ms** mean (`0.931 ms` median, `2.134 ms` p95) → **902.4 FPS** | < 3.5% of 33.3 ms frame budget |
| **MJPEG HUD Composite + JPEG Encode (`render`)** | **0.419 ms** mean (`0.387 ms` median, `0.586 ms` p95) → **2,386.5 FPS** | **2.428 ms** mean (`1.071 ms` median, `2.191 ms` p95) → **411.8 FPS** | < 7.5% of 33.3 ms frame budget |
| **Combined Vision + HUD Pipeline** | **0.857 ms** mean → **1,166.5 FPS** | **3.536 ms** mean → **282.8 FPS** | Well within 30 FPS camera capture cadence |

---

## 2. Lateral Error Accuracy Sweep (Noisy Synthetic Frames, `σ = 6.0`)

Across 11 lateral offsets spanning `-110 px` to `+110 px` on `320×240` frames:
- **Detection Rate**: `11 / 11` (`100%`)
- **FSM Mode Classification (`GO` vs `RECENTRE`)**: `11 / 11` (`100%`)
- **Maximum Centroid Error**: **`0.00 px`**

| True Offset | Measured Error | Abs Diff | Selected Mode | Match |
| ----------- | -------------- | -------- | ------------- | ----- |
| `-110 px` | `-110.00 px` | `0.00 px` | `RECENTRE` | Pass |
| `-80 px` | `-80.00 px` | `0.00 px` | `RECENTRE` | Pass |
| `-50 px` | `-50.00 px` | `0.00 px` | `RECENTRE` | Pass |
| `-30 px` | `-30.00 px` | `0.00 px` | `GO` | Pass |
| `-15 px` | `-15.00 px` | `0.00 px` | `GO` | Pass |
| `0 px` | `0.00 px` | `0.00 px` | `GO` | Pass |
| `+15 px` | `+15.00 px` | `0.00 px` | `GO` | Pass |
| `+30 px` | `+30.00 px` | `0.00 px` | `GO` | Pass |
| `+50 px` | `+50.00 px` | `0.00 px` | `RECENTRE` | Pass |
| `+80 px` | `+80.00 px` | `0.00 px` | `RECENTRE` | Pass |
| `+110 px` | `+110.00 px` | `0.00 px` | `RECENTRE` | Pass |

---

## 3. End-to-End Hardware-in-the-Loop Emulation (PTY Serial + Live MJPEG Stream)

Tested `pi/green_go.py` end-to-end against a Linux PTY Arduino Uno emulator (`115200` baud protocol) and a live 25 FPS HTTP MJPEG camera feed:
- **Serial Handshake**: `P` → `PONG` verified
- **Ultrasonic Polling**: `D` → `D,85` parsed (`dist=85cm`)
- **Centred Tracking**: Emitted `ON TAPE - FORWARD` and `M,149,150,200` commands
- **Off-Centre Recovery**: Shifted tape `+80 px` → emitted `NUDGE error=+80 right` with `M,135,-135,...` pivot pulses → resumed `CENTRED` → `ON TAPE - FORWARD`
- **Obstacle Safety Lockout**: Injected `D,12` (`< 20 cm`) → emitted `OBSTACLE 12 cm - STOPPED` and `S`
- **Camera Stall Watchdog**: Stopped incoming frames → emitted `NO FRAME from camera - STOPPED` and `S`
- **Live Browser HUD**: `GET /` returned `200 OK` HTML page; `GET /stream` returned valid `multipart/x-mixed-replace` JPEG frames (`0xFF 0xD8` SOI verified)

> **Scope Note**: Unit tests, benchmarks, and PTY serial emulation run deterministically in CI/local environments without physical Raspberry Pi GPIO/webcam or AVR flashing hardware attached. Arduino sketches (`arduino/robot_slave/robot_slave.ino` and `arduino/motor_test/motor_test.ino`) are validated on the physical Uno via the Arduino IDE.

---

## Reproduce Locally

```bash
python3 -m unittest discover -s tests -v
python3 tests/benchmark.py --iterations 500
```
