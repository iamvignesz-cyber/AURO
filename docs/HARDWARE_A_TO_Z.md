# Hardware Engineering Guide (A to Z) — Meta Monkey 4WD Green Line Robot

![Full assembled 4WD robot hardware on workbench](images/assembled-hardware.jpg)

This document covers the complete **hardware architecture, power distribution, wiring, mechanical assembly, kinematics, safety electronics, and calibration** for the **Meta Monkey 4WD Green Line Following Robot**.

---

## A. System Overview & Split-Compute Hardware Design

The robot uses a **two-tier embedded hardware architecture** so high-bandwidth computer vision never blocks deterministic motor safety:

1. **High-Level Vision Computer — Raspberry Pi 4**:
   - Captures `320×240` MJPG video from a front-mounted **Logitech C270 USB Webcam**.
   - Runs OpenCV HSV segmentation and dual-band centroid tracking (`pi/green_go.py`).
   - Streams a live MJPEG diagnostics HUD over Wi-Fi (`http://<pi-ip>:8080`).
   - Sends compact ASCII motion/poll commands over USB serial (`115200` baud) to the Arduino Uno.
2. **Low-Level Real-Time Safety & Motor Controller — Arduino Uno**:
   - Drives the **L298N Dual H-Bridge** via PWM (`ENA`, `ENB`) and direction pins (`IN1..IN4`).
   - Independently polls the **HC-SR04 Ultrasonic Sensor** every `60 ms`.
   - Enforces a **hardware-autonomous latched emergency stop** (`< 20 cm` 2-hit obstacle lockout OR `3` consecutive `-1` missing-echo sensor faults) and a **`500 ms` motion pulse watchdog**, so even if the Raspberry Pi freezes, the USB cable disconnects, or the HC-SR04 unplugs, motors halt and remain latched until an explicit `R` reset passes a healthy ping check.

---

## B. Complete Bill of Materials (Observed Hardware Build)

| # | Subsystem | Component | Role in Build |
| - | --------- | --------- | ------------- |
| 1 | **Chassis** | Double-deck laser-cut acrylic 4WD chassis + brass hex standoffs | Structural frame separating lower motor bay from upper electronics deck |
| 2 | **Actuators** | 4× Yellow BO geared DC motors + 4× yellow-rim rubber wheels | 4-wheel skid-steer propulsion (`2×` left parallel, `2×` right parallel) |
| 3 | **Motor Driver** | L298N Dual H-Bridge module (with heatsink) | Converts Arduino 5V logic + PWM into high-current bidirectional drive for left/right motor banks |
| 4 | **Motor Battery** | 3× 18650 Li-ion battery holder (~11.1 V nominal / 12.6 V charged) | Dedicated motor power rail wired to L298N `+12V` / `GND` |
| 5 | **Logic Power** | 5V USB Power Bank | Isolated 5V supply for Raspberry Pi 4 (prevents brownouts/reboots during 4WD motor current spikes) |
| 6 | **Vision Compute** | Raspberry Pi 4 Model B | Runs OpenCV vision loop, control FSM, and `:8080` MJPEG HUD |
| 7 | **Camera** | Logitech C270 HD USB Webcam | Front-mounted tilted downward to view near (`y=170..240`) and far (`y=90..170`) tape bands |
| 8 | **MCU / Safety** | Arduino Uno (ATmega328P) + USB-A-to-USB-B cable | Real-time PWM motor controller, HC-SR04 polling, serial watchdog |
| 9 | **Obstacle Sensor** | HC-SR04 Ultrasonic Rangefinder | Front obstacle detection (`STOP_CM = 20 cm`, 2-hit debounce) |
| 10 | **Track Target** | Green PVC insulation tape | High-saturation green line target (`H: 35..95`, `S: 55..255`, `V: 45..255`) |

---

## C. Power Distribution & Grounding Topology

```text
[ 3x 18650 Li-ion Pack (~11.1V - 12.6V) ]
   ├── (+) ──────────────────────────► L298N +12V Screw Terminal
   └── (-) ───┬──────────────────────► L298N GND Screw Terminal
              │  (COMMON GROUND)
              └──────────────────────► Arduino Uno GND Pin

[ 5V USB Power Bank ]
   └── USB-C ────────────────────────► Raspberry Pi 4 Power Input
                                            │
                                      USB-A │ (Data + 5V Logic + GND)
                                            ▼
                                     [ Arduino Uno USB-B ]
```

### Why Dual Isolated Power Rails + Common Ground?
- **Voltage Drop Protection**: When all 4 BO motors stall or reverse simultaneously during a skid-steer pivot (`PIVOT_PWM = 135`), battery terminal voltage sags momentarily. Keeping the Raspberry Pi 4 on a separate **5V USB power bank** prevents Pi under-voltage throttling or rebooting.
- **L298N Voltage Drop & Motor Protection**: The bipolar L298N drops ~`1.8V–2.2V` across its H-bridge transistors, so an ~`11.1V` 3S Li-ion pack (`12.6V` fully charged) delivers ~`9–10V` peak to `6V` BO gearmotors. Both `arduino/robot_slave/robot_slave.ino` (`MAX_PWM_ABS = 175`) and `pi/config.json` (`max_pwm = 175`) cap duty cycle to protect the motors. Always equip the 3S 18650 pack with a **3S BMS or inline fuse** for over-current/short-circuit protection.
- **Mandatory Common Ground**: The 3S battery negative terminal, L298N `GND`, and Arduino Uno `GND` **must** share a common reference so `ENA/ENB/IN1..IN4` logic levels are valid.

---

## D. Pin-by-Pin Wiring Matrix

### 1. Arduino Uno ↔ L298N Motor Driver

| Arduino Uno Pin | L298N Pin | Function | Configuration Note |
| --------------- | --------- | -------- | ------------------ |
| `D5` (PWM) | `ENA` | Left motor bank speed | **Remove `ENA` 5V jumper cap** on L298N |
| `D6` (PWM) | `ENB` | Right motor bank speed | **Remove `ENB` 5V jumper cap** on L298N |
| `D7` (Digital) | `IN1` | Left bank direction A | `HIGH` + `IN2=LOW` = Forward (with `LEFT_POLARITY=1`) |
| `D8` (Digital) | `IN2` | Left bank direction B | `LOW` + `IN1=HIGH` = Forward |
| `D9` (Digital) | `IN3` | Right bank direction A | `HIGH` + `IN4=LOW` = Forward (with `RIGHT_POLARITY=1`) |
| `D10` (Digital) | `IN4` | Right bank direction B | `LOW` + `IN3=HIGH` = Forward |
| `GND` | `GND` | Shared logic/motor ground | Tied directly to 3×18650 `(-)` |

### 2. L298N ↔ 4WD BO Motors (Parallel Bank Wiring)

| L298N Terminal | Motors Connected | Polarity Verification |
| -------------- | ---------------- | --------------------- |
| `OUT1` & `OUT2` | Front-Left BO Motor + Rear-Left BO Motor (wired in parallel) | Run `arduino/motor_test/motor_test.ino` — both left wheels must spin forward during `"LEFT pair forward"`. If one wheel spins backward, swap that motor's two wires; if both spin backward, swap `OUT1`/`OUT2` or set `LEFT_POLARITY = -1`. |
| `OUT3` & `OUT4` | Front-Right BO Motor + Rear-Right BO Motor (wired in parallel) | Run `arduino/motor_test/motor_test.ino` — both right wheels must spin forward during `"RIGHT pair forward"`. Fix reverse spin by swapping leads or setting `RIGHT_POLARITY = -1`. |

### 3. Arduino Uno ↔ HC-SR04 Ultrasonic Sensor

| HC-SR04 Pin | Arduino Uno Pin | Notes |
| ----------- | --------------- | ----- |
| `VCC` | `5V` | Regulated 5V from Arduino Uno |
| `TRIG` | `D12` | 10 µs trigger pulse every `60 ms` |
| `ECHO` | `D11` | `pulseIn(ECHO, HIGH, 25000)` timeout (~4 m max range, `> 400 cm` returns `-1`) |
| `GND` | `GND` | Common ground |

---

## E. Mechanical Assembly Breakdown

| Build Stage | Reference Photo | Engineering Notes |
| ----------- | --------------- | ----------------- |
| **Lower Motor Bay** | ![Motors side view](images/motors-side.jpg) | Four BO motors are secured with acrylic T-brackets and M3 bolts; motor leads route upward through the central deck cutout. |
| **Chassis Clearance** | ![Chassis front view](images/chassis-front.jpg) | Brass hex standoffs create a rigid two-tier frame, keeping wiring protected between decks while leaving the top deck clear for the L298N, 3×18650 holder, Pi 4, and Uno. |
| **Deck Routing** | ![Chassis top view](images/chassis-top.jpg) / ![Underside](images/chassis-underside.jpg) | Central slots minimize wire strain and keep jumper leads away from tire sidewalls. |
| **Sensor Mounting** | ![Full assembled hardware](images/assembled-hardware.jpg) | Logitech C270 clips onto the front edge angled downward so the green tape occupies `y = 90..240` in the `320×240` frame; HC-SR04 faces forward unobstructed. |

---

## F. Vision, Control Theory & 4WD Skid-Steer Tuning

### 1. Dual-Band Centroid Tracking (`pi/green_go.py`)
1. Incoming `320×240` BGR frame undergoes a `5×5` Gaussian blur and conversion to HSV.
2. Binary mask extracts green tape (`GREEN_LO = [35, 55, 45]`, `GREEN_HI = [95, 255, 255]`), cleaned with morphological `OPEN` (`3×3`) and `CLOSE` (`3×3`, 2 iterations).
3. At least `MIN_PIXELS = 300` white pixels must exist inside `y = 90..240`.
4. Two horizontal bands are analyzed via `band_cx()`:
   - **Near Band (`y = 170..240`)**: Immediate lateral alignment under the nose.
   - **Far Band (`y = 90..170`)**: Lookahead curvature preview.
5. Weighted lateral error (in pixels, positive = tape is right of centre):
   $$\text{err} = 0.6 \cdot (\text{near} - 160) + 0.4 \cdot (\text{far} - 160) - \text{CENTER\_OFFSET}$$

### 2. Two-Stage State Machine (`GO` ↔ `RECENTRE`)
- **Debounce**: Requires `2` consecutive green frames (`green_count >= 2`) before moving; otherwise immediately sends `S` (`NO GREEN - STOPPED`).
- **`GO` Mode (`|err| <= 30 px`)**:
  - Drives forward with PID steering (`PidConfig`: `kp = 0.28`, `ki = 0.015`, `kd = 0.08`, `integral_limit = 180.0`) and PWM slew-rate limiting:
    $$\text{left} = 150 + \text{pid}(\text{err}), \quad \text{right} = 150 - \text{pid}(\text{err})$$
  - Both values are clamped to `[MIN_PWM, MAX_PWM]` (`130..175`) so BO motors never stall below static friction or exceed safe `6 V` RMS limits.
- **`RECENTRE` Mode (`|err| > 30 px`)**:
  - Stops forward motion, then executes short opposite-wheel 4WD skid-steer pivot pulses (`±135 PWM`) with adaptive pulse width `ms = min(100, 35 + 0.8 * |err|)` followed by `SETTLE_S = 0.35 s` so motion blur clears before re-measuring.
  - Resumes `GO` once `|err| <= 15 px` (hysteresis prevents mode chattering).
  - Halts after `RECENTRE_TIMEOUT_S = 12.0 s` if alignment cannot be recovered.

### 3. Hardware Fail-Safes (`arduino/robot_slave/robot_slave.ino`)
- **Command Watchdog**: Every `M,L,R,ms` command requires `1 <= ms <= 500` and strict integer parsing. The Arduino automatically stops motors when `millis() >= stopAt`—halting within `0.5 s` if the Pi freezes.
- **Sensor Fail-Safe (`-1`) & Latched Lockout**: Missing HC-SR04 echoes (`pulseIn == 0`) return `-1` (never a fake clear distance). Two consecutive pings `< 20 cm` latch `FAULT_OBSTACLE`, three consecutive `-1` pings latch `FAULT_SENSOR`, and `E` latches `FAULT_ESTOP`. All `M` commands are rejected (`ERR,LATCHED`) until an explicit `R` command passes a healthy `>= 20 cm` ping.
- **Camera & Serial Watchdog**: If no new camera frame arrives for `> 0.5 s` or USB serial disconnects (`SERIAL_DISCONNECTED`), the Pi halts motion cleanly.

---

## G. Pre-Run Competition Checklist

1. **Polarity Check**: Flash `arduino/motor_test/motor_test.ino`, elevate the chassis off the table, and confirm all 4 wheels rotate forward together.
2. **Firmware Flash**: Flash `arduino/robot_slave/robot_slave.ino` (`115200` baud).
3. **Webcam Exposure Lock**: Run `./pi/cam_setup.sh` after plugging the Logitech C270 into the Raspberry Pi 4 so arena lights don't trigger auto-exposure shifts.
4. **Live HUD Calibration**: Start `python3 pi/green_go.py` and open `http://<pi-ip>:8080`. Verify the right-hand green mask cleanly isolates the green tape with minimal floor noise, and verify `err` reads near `0` when the chassis sits centred on the track.
