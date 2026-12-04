# Meta Monkey — 4WD Green Line Following Robot

> Built for **VIT — Clash of Commits (Major League Hacking)**

An autonomous **4-wheel drive (4WD) skid-steer line-following robot** powered by a **Raspberry Pi 4**, **Arduino Uno**, **L298N dual H-bridge motor driver**, **USB webcam**, and **HC-SR04 ultrasonic sensor**.

Instead of relying on traditional bottom-mounted IR arrays that struggle with colored tape on varied surfaces, the robot uses **computer vision (OpenCV HSV thresholding + dual-band centroid tracking)** at ~30 fps on the Raspberry Pi 4, paired with a deterministic **Arduino Uno safety & motor slave** over USB serial (`115200` baud).

---

## Key Features

- **4WD Differential / Skid-Steer Drive**: Four BO geared DC motors mounted in a double-deck acrylic chassis (left pair wired in parallel to `OUT1/OUT2`, right pair wired in parallel to `OUT3/OUT4`).
- **Dual-Band Vision Tracking (No ML Overhead)**:
  - Converts 320×240 webcam frames to HSV with Gaussian blur and morphological open/close filtering (`GREEN_LO = [35, 55, 45]`, `GREEN_HI = [95, 255, 255]`).
  - Tracks both a **near band** (`y = 170..240`) and **far band** (`y = 90..170`) to compute a weighted lateral error (`0.6 * near + 0.4 * far`).
- **Two-Stage Control Loop (`GO` & `RECENTRE`)**:
  - **On tape (`|err| <= 30 px`)**: Drives forward with gentle proportional steering (`STEER_GAIN = 0.12`).
  - **Off centre (`|err| > 30 px`)**: Stops and executes short timed pivot nudges (`PIVOT_PWM = 135`) with settle pauses (`0.35 s`) until centred within `±15 px`.
- **Fail-Safe Hardware & Software Stops**:
  - Stops immediately on missing green tape, stale/missing camera frames (`> 0.5 s`), recentre timeout (`12 s`), or obstacles closer than **`20 cm`** (verified by 2 consecutive HC-SR04 readings on the Arduino Uno, which never auto-resumes on its own).
  - Arduino motor commands enforce a maximum pulse duration (`1..2000 ms`) watchdog so a disconnected Pi cannot leave motors spinning.
- **Live Browser HUD (`:8080`)**: Built-in MJPEG HTTP stream showing the annotated camera feed side-by-side with the binary green HSV mask, live pixel error, robot state, and ultrasonic distance.

---

## Hardware Build

| Top Deck & Wiring | Front Clearance & 4WD Standoffs |
| :---: | :---: |
| ![4WD chassis top view](docs/images/chassis-top.jpg) | ![4WD chassis front view](docs/images/chassis-front.jpg) |

| Underside Chassis Layout | Side View of Dual BO Motors |
| :---: | :---: |
| ![4WD chassis underside](docs/images/chassis-underside.jpg) | ![Side view of yellow BO motors](docs/images/motors-side.jpg) |

### Bill of Materials

- **Chassis**: 4WD double-deck laser-cut acrylic robot chassis with brass standoffs
- **Motors**: 4× yellow BO geared DC motors + 4× wheels (left pair in parallel, right pair in parallel)
- **Motor Driver**: L298N Dual H-Bridge Motor Driver
- **High-Level Compute**: Raspberry Pi 4 (running Python + OpenCV)
- **Low-Level Controller**: Arduino Uno (connected to Raspberry Pi via USB)
- **Vision Sensor**: USB Webcam (e.g. Logitech C270, manual exposure locked via `v4l2-ctl`)
- **Obstacle Sensor**: HC-SR04 Ultrasonic Distance Sensor
- **Power**: Battery pack powering the L298N + Pi power bank / regulated 5V supply (common GND shared across battery, L298N, and Arduino Uno)

---

## Architecture

```text
+--------------------+   USB MJPEG (320x240)   +-------------------------+
|    USB Webcam      | ----------------------> |     Raspberry Pi 4      |
| (Manual Exposure)  |                         |   pi/green_go.py        |
+--------------------+                         | - HSV green mask        |
                                               | - Near/far band error   |
+--------------------+   HTTP :8080 (/stream)  | - GO / RECENTRE FSM     |
|  Browser Live HUD  | <---------------------- +-----------+-------------+
+--------------------+                                     |
                                                USB Serial | 115200 baud
                                      (P | M,L,R,ms | S | D)
                                                           v
+--------------------+                         +-------------------------+
|  HC-SR04 Sensor    | <---------------------> |       Arduino Uno       |
|  (TRIG=12, ECHO=11)|     60 ms ping loop     | arduino/robot_slave.ino |
+--------------------+                         +-----------+-------------+
                                                           |
                                               PWM + Dir   | (D5..D10)
                                                           v
                                               +-------------------------+
                                               |   L298N Motor Driver    |
                                               | OUT1/2 -> Left 2 Motors |
                                               | OUT3/4 -> Right 2 Motors|
                                               +-------------------------+
```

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
│   └── images/                      # Hardware build photos
├── tests/
│   └── test_green_go.py             # Vision, PWM, and live MJPEG HUD unit tests
├── .github/workflows/ci.yml         # Automated CI checks on push & PR
├── .gitignore
└── README.md
```

---

## Arduino Uno & L298N Wiring

| Signal | Arduino Pin | Connected To |
| ------ | ----------- | ------------ |
| `ENA`  | `D5`        | L298N Left-pair PWM enable (jumper cap removed) |
| `ENB`  | `D6`        | L298N Right-pair PWM enable (jumper cap removed) |
| `IN1`  | `D7`        | L298N Left-pair direction A |
| `IN2`  | `D8`        | L298N Left-pair direction B |
| `IN3`  | `D9`        | L298N Right-pair direction A |
| `IN4`  | `D10`       | L298N Right-pair direction B |
| `ECHO` | `D11`       | HC-SR04 Echo |
| `TRIG` | `D12`       | HC-SR04 Trigger |

> **Important:**
> 1. Remove the `ENA` and `ENB` jumper caps on the L298N so `D5` and `D6` control PWM speed.
> 2. Connect a **common ground (`GND`)** between the motor battery, L298N, and Arduino Uno.
> 3. Wire the front-left and rear-left motors in parallel to `OUT1/OUT2`, and the front-right and rear-right motors in parallel to `OUT3/OUT4`. If a wheel spins backwards, swap its two motor leads or flip `LEFT_POLARITY` / `RIGHT_POLARITY` in `arduino/robot_slave/robot_slave.ino`.

---

## Serial Protocol (`115200` baud, newline-terminated)

| Command (Pi → Uno) | Response / Behavior |
| ------------------ | ------------------- |
| `P` | Replies `PONG` |
| `M,<left>,<right>,<duration_ms>` | Drives left & right motor pairs (`-255..255`) for `duration_ms` (clamped `1..2000` ms; blocked if obstacle `< 20 cm`) |
| `S` | Stops all motors immediately |
| `D` | Replies `D,<cm>` with the latest ultrasonic reading |

---

## Setup & Run

### 1. Flash & Verify Arduino Uno

1. First upload `arduino/motor_test/motor_test.ino` to verify all 4 wheels spin in the expected forward/backward directions.
2. Upload `arduino/robot_slave/robot_slave.ino` to the Arduino Uno and connect it to the Raspberry Pi via USB.

### 2. Install Python Dependencies (Raspberry Pi)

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

To test the vision pipeline and HSV mask on any machine **without** an Arduino connected:

```bash
python3 pi/green_go.py --camera 0 --dry-run
```

### 4. Open Live View HUD

Open `http://<pi-ip>:8080` in any browser on the same network to view the annotated camera feed (left) and green HSV mask (right).

### 5. Run Automated Tests

```bash
python3 -m unittest discover -s tests -v
```

---

## 4WD Tuning Notes

Because a 4-wheel skid-steer chassis experiences higher lateral tire scrub when pivoting than a 2WD + caster robot:

- **`MIN_PWM` (`130`) & `PIVOT_PWM` (`135`)**: Ensure `PIVOT_PWM` is high enough to overcome static friction on your arena surface; increase toward `150–170` if nudges stall on high-grip mats.
- **`GREEN_LO` / `GREEN_HI`**: Use the `:8080` live view mask side to tune HSV bounds under your competition venue's lighting after running `pi/cam_setup.sh`.
- **`CENTER_OFFSET`**: Set this to the residual `err` reported in the HUD when the robot is physically centred over the green tape.
