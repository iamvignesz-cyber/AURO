# Meta Monkey — 4WD Green Line Following Robot

> Built for **VIT — Clash of Commits (Major League Hacking)**  
> **Live Hardware Demo & Interactive Simulator:** https://meta-monkey-4wd-robot.vercel.app  
> **Demo Video (H.264 MP4):** https://meta-monkey-4wd-robot.vercel.app/demo.mp4

![Full assembled 4WD robot hardware — chassis, Logitech C270 webcam, L298N driver, 3S 18650 battery, Raspberry Pi 4, Arduino Uno, HC-SR04, and green tape](docs/images/assembled-hardware.jpg)

An autonomous **4-wheel drive (4WD) skid-steer line-following hardware robot** combining a **Raspberry Pi 4** vision computer, **Arduino Uno** real-time safety & motor controller, **L298N dual H-bridge driver**, **Logitech C270 USB webcam**, **HC-SR04 ultrasonic sensor**, and **3× 18650 Li-ion power pack**.

Instead of traditional bottom-mounted IR sensor arrays that struggle with colored tape on varied surfaces, the robot uses **OpenCV HSV segmentation + dual-band centroid tracking** on the Raspberry Pi 4 while offloading deterministic PWM motor timing, `2000 ms` command watchdogs, and `< 20 cm` ultrasonic emergency stops to the Arduino Uno over USB serial (`115200` baud).

> **Deep Dives:**
> - [**Complete A-to-Z Hardware Engineering Guide**](docs/HARDWARE_A_TO_Z.md) — BOM, dual-rail power topology, pin-by-pin wiring matrix, 4WD skid-steer kinematics, and competition calibration checklist.
> - [**Benchmarks & Verification Report**](docs/BENCHMARKS.md) — Measured vision/HUD latency, lateral error sweep, and live PTY hardware-in-the-loop test results.

---

## Why Vision Over IR & Real-World Applications

Traditional bottom-mounted IR arrays fail on colored floor tape, glossy surfaces, and uneven indoor glare—while buried magnetic guidewires cost thousands to reroute. Meta Monkey uses peel-and-stick green tape + a USB webcam + an Arduino ultrasonic safety slave so routes can be changed in minutes:

- **Warehouse & Logistics AGVs**: Autonomous tote carriers following green aisle lanes between racks, halting immediately when workers step within `< 20 cm`.
- **Hospital & Pharmacy Delivery Carts**: Smooth curved-corridor navigation across glossy floors without RF interference.
- **Smart Factory Assembly Lanes**: Reconfigurable floor routing between manufacturing cells with remote `:8080` browser HUD monitoring.
- **Smart Greenhouse & Lab Haulage Rovers**: Manual `v4l2-ctl` exposure lock stabilizes green segmentation under shifting ambient daylight.

---

## Key Hardware & Firmware Capabilities

- **4WD Differential / Skid-Steer Propulsion**: Four yellow BO geared DC motors mounted in a double-deck laser-cut acrylic chassis (`OUT1/OUT2` driving the left pair in parallel; `OUT3/OUT4` driving the right pair in parallel).
- **Isolated Dual-Rail Power Architecture**: A **3× 18650 Li-ion battery pack** (~11.1 V nominal) powers the L298N motor driver while a dedicated **5V USB power bank** powers the Raspberry Pi 4 (with common ground shared across battery, L298N, and Arduino Uno) to prevent Pi brownouts during 4WD skid-steer pivots.
- **Dual-Band Vision Tracking (`pi/green_go.py`)**:
  - Converts `320×240` webcam frames to HSV with Gaussian blur + morphological open/close filtering (`GREEN_LO = [35, 55, 45]`, `GREEN_HI = [95, 255, 255]`).
  - Tracks both a **near band** (`y = 170..240`) and **far band** (`y = 90..170`) to compute weighted lateral error (`0.6 * near + 0.4 * far`).
- **Two-Stage Control Loop (`GO` & `RECENTRE`)**:
  - **On tape (`|err| <= 30 px`)**: Drives forward (`FORWARD_PWM = 150`) with gentle proportional steering (`STEER_GAIN = 0.12`).
  - **Off centre (`|err| > 30 px`)**: Stops and executes short timed pivot nudges (`PIVOT_PWM = 135`) with settle pauses (`0.35 s`) until centred within `±15 px`.
- **Fail-Safe Hardware & Software Stops**:
  - Stops immediately on missing green tape, stale/missing camera frames (`> 0.5 s`), recentre timeout (`12 s`), or obstacles closer than **`20 cm`** (verified by 2 consecutive HC-SR04 readings on the Arduino Uno, never auto-resuming on its own).
  - Arduino motor commands enforce a `1..2000 ms` pulse duration watchdog so a disconnected Pi cannot leave motors spinning.
- **Live Browser HUD (`:8080`)**: Built-in MJPEG HTTP stream showing the annotated camera feed side-by-side with the binary green HSV mask, live pixel error, robot state, and ultrasonic distance.

---

## Hardware Build Gallery

| Top Deck & Wiring | Front Clearance & Standoffs |
| :---: | :---: |
| ![4WD chassis top view](docs/images/chassis-top.jpg) | ![4WD chassis front view](docs/images/chassis-front.jpg) |

| Underside Chassis Layout | Side View of Dual BO Motors |
| :---: | :---: |
| ![4WD chassis underside](docs/images/chassis-underside.jpg) | ![Side view of yellow BO motors](docs/images/motors-side.jpg) |

---

## System & Power Architecture

```text
                       +--------------------------+
                       | 5V USB Power Bank        |
                       +------------+-------------+
                                    | USB-C (Isolated Logic Power)
                                    v
+--------------------+ MJPG  +--------------------+ HTTP :8080 +-------------------+
| Logitech C270 Cam  | ----> |   Raspberry Pi 4   | ---------> | Browser Live HUD  |
| (Manual Exposure)  |  USB  |   pi/green_go.py   |  (/stream) | (Feed | HSV Mask) |
+--------------------+       +---------+----------+            +-------------------+
                                       | USB Serial (115200 baud)
                                       | P | M,L,R,ms | S | D
                                       v
+--------------------+ 60 ms +--------------------+  PWM/Dir   +-------------------+
|  HC-SR04 Sensor    | <---> |    Arduino Uno     | ---------> | L298N Motor Driver|
| (TRIG=12, ECHO=11) | ping  |  robot_slave.ino   | (D5..D10)  | OUT1/2 -> Left 2  |
+--------------------+       +--------------------+            | OUT3/4 -> Right 2 |
                                       ^                       +---------+---------+
                                       | Common GND                      ^
                                       +---------------+-----------------+
                                                       |
                                          +------------+------------+
                                          | 3x 18650 Li-Ion (~11.1V)|
                                          +-------------------------+
```

---

## Arduino Uno & L298N Pinout

| Signal | Arduino Pin | Connected To |
| ------ | ----------- | ------------ |
| `ENA`  | `D5`        | L298N Left-pair PWM enable (**remove jumper cap**) |
| `ENB`  | `D6`        | L298N Right-pair PWM enable (**remove jumper cap**) |
| `IN1`  | `D7`        | L298N Left-pair direction A |
| `IN2`  | `D8`        | L298N Left-pair direction B |
| `IN3`  | `D9`        | L298N Right-pair direction A |
| `IN4`  | `D10`       | L298N Right-pair direction B |
| `ECHO` | `D11`       | HC-SR04 Echo |
| `TRIG` | `D12`       | HC-SR04 Trigger |

> Full wiring and polarity checklist: see [docs/HARDWARE_A_TO_Z.md](docs/HARDWARE_A_TO_Z.md).

---

## Serial Protocol (`115200` baud, newline-terminated)

| Command (Pi → Uno) | Response / Behavior |
| ------------------ | ------------------- |
| `P` | Replies `PONG` |
| `M,<left>,<right>,<duration_ms>` | Drives left & right motor pairs (`-255..255`) for `duration_ms` (clamped `1..2000` ms; blocked if obstacle `< 20 cm`) |
| `S` | Stops all motors immediately |
| `D` | Replies `D,<cm>` with the latest ultrasonic reading |

---

## Measured Benchmarks

| Metric | Result (WSL Linux) | Result (Windows) |
| ------ | ------------------ | ---------------- |
| Vision HSV + Dual-Band Centroid (`find_tape`) | **0.438 ms** mean (**2,282 FPS**) | **1.108 ms** mean (**902 FPS**) |
| MJPEG HUD Composite + JPEG Encode (`render`) | **0.419 ms** mean (**2,386 FPS**) | **2.428 ms** mean (**412 FPS**) |
| Combined Vision + HUD Pipeline | **0.857 ms** mean (**1,166 FPS**) | **3.536 ms** mean (**283 FPS**) |
| Lateral Offset Sweep (`-110 px` to `+110 px`, `σ=6.0` noise) | **0.00 px** max centroid error, **11/11** modes exact | **0.00 px** max centroid error, **11/11** modes exact |

See [docs/BENCHMARKS.md](docs/BENCHMARKS.md) for the full latency percentiles, offset sweep table, and PTY serial hardware-in-the-loop verification results.

---

## Repository Layout

```text
VIT---CLASH-OF-COMMITS---META-MONKEY/
├── pi/
│   ├── green_go.py                  # Vision loop, MJPEG live view (:8080), & Uno serial control
│   ├── cam_setup.sh                 # Locks webcam manual exposure via v4l2-ctl for steady ~30 fps
│   └── requirements.txt             # Python dependencies (opencv-python, numpy, pyserial)
├── arduino/
│   ├── robot_slave/robot_slave.ino  # Serial motor + HC-SR04 safety slave (115200 baud)
│   └── motor_test/motor_test.ino    # Standalone 4WD motor & polarity verification sketch
├── docs/
│   ├── HARDWARE_A_TO_Z.md           # Complete A-to-Z hardware, power, wiring & tuning guide
│   ├── BENCHMARKS.md                # Latency, accuracy sweep, and HIL test report
│   └── images/                      # Hardware assembly & chassis build photos
├── web/
│   ├── index.html                   # Live Vercel showcase & interactive green_go.py simulator
│   ├── styles.css
│   ├── app.js
│   ├── demo.mp4                     # 1280x720 H.264 hardware + OpenCV HUD demo video
│   └── images/                      # Static assets for Vercel deployment
├── tests/
│   ├── test_green_go.py             # Vision, PWM, and live MJPEG HUD unit tests
│   └── benchmark.py                 # Reproducible latency & lateral-error benchmark suite
├── .github/workflows/ci.yml         # Automated syntax, unit test & benchmark CI
├── vercel.json                      # Vercel static deployment config (outputDirectory: web)
├── .gitattributes                   # Enforces LF line endings for shell/code files
├── .gitignore
└── README.md
```

---

## Setup & Run

### 1. Flash & Verify Arduino Uno
1. Upload `arduino/motor_test/motor_test.ino` to verify all 4 wheels rotate forward together.
2. Upload `arduino/robot_slave/robot_slave.ino` and connect the Uno to the Raspberry Pi 4 over USB.

### 2. Install Python Dependencies (Raspberry Pi 4)
```bash
python3 -m venv ~/mlenv
source ~/mlenv/bin/activate
pip install -r pi/requirements.txt
```

### 3. Lock Webcam Exposure & Launch Controller
```bash
chmod +x pi/cam_setup.sh
./pi/cam_setup.sh
python3 pi/green_go.py --camera /dev/v4l/by-id/<your-webcam>-video-index0
```

Dry-run vision + HUD test without an Arduino attached:
```bash
python3 pi/green_go.py --camera 0 --dry-run
```

### 4. Run Automated Tests & Benchmarks
```bash
python3 -m unittest discover -s tests -v
python3 tests/benchmark.py --iterations 500
```
