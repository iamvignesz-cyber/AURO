# Innovation, Novelty & Brutally Honest Comparison

## 1. Where Meta Monkey Differs (No-BS Comparison)

| Dimension | Traditional IR Array Line Follower | Buried Magnetic / Wire AGV | High-End LiDAR / ROS Bot | **Meta Monkey (Split-Compute)** |
| --------- | ---------------------------------- | -------------------------- | ------------------------ | ------------------------------- |
| **Colored Tape (Green/Blue/Red)** | Fails or erratic on low IR contrast | N/A (requires concrete trench) | Works (heavy compute) | **Reliable**: HSV Hue `35..95` isolates green tape cleanly |
| **Floor Glare & Stray Reflections** | False triggers on glossy tiles | Immune | Immune | **Filtered**: `v4l2-ctl` manual exposure lock + `connectedComponentsWithStats` largest-blob filtering |
| **Curvature Lookahead** | Blind beyond nose (~2 cm) | Blind | Full 2D map (`$500+`) | **Dual-Band Preview**: Near (`y=170..240`, `0.6x`) + Far (`y=90..170`, `0.4x`) bands |
| **Safety When OS/Script Hangs** | MCU-only (often no watchdog) | Industrial PLC | Depends on ROS node watchdog | **Deterministic AVR Slave**: `500 ms` pulse watchdog + `-1` fail-safe sonar + latched fault lockout (`R` reset) |
| **Rerouting Cost** | Tape (`<$5`), fragile | High (floor cutting) | Software map update | **Peel-and-Stick Green Tape (`<$5`)**, reroutable in 5 minutes |
| **Hardware BOM Cost** | `~$25` | `$2,000+` | `$400–$1,200+` | **`~$95–$120`** (Pi 4 + Uno + C270 + L298N + 4WD chassis + 3S pack) |

---

## 2. Core Technical Innovations

1. **Buffer-Reusing ROI-Only Vision Pipeline (`pi/robot/vision.py`)**:
   - Processes only `y = 90..240` (`37.5%` fewer pixels than full `320×240`) inside pre-allocated OpenCV buffers (`_blur_buf`, `_hsv_buf`, `_mask_roi`, `_morph_tmp`).
   - Uses `connectedComponentsWithStats` rather than naive `(cols[0] + cols[-1]) / 2.0` so a single green reflection on the opposite edge of the frame cannot hijack the steering setpoint.
   - Computes real-time **tracking confidence (`0.0..1.0`)** from component dominance vs. background ROI noise and dual-band agreement.
2. **Fail-Safe Split-Compute Hardware Isolation (`arduino/robot_slave/robot_slave.ino`)**:
   - **Never Fails Open**: `readCm()` returns `-1` on missing echo (`pulseIn == 0`) or out-of-range (`> 400 cm`). Three consecutive `-1` reads latch `FAULT_SENSOR` and cut motor PWM.
   - **True Latched Fault Lockout**: Two `< 20 cm` readings latch `FAULT_OBSTACLE`; `E` latches `FAULT_ESTOP`. Once latched, `M` commands return `ERR,LATCHED` even after the obstacle leaves, requiring explicit `R` recovery *after* a healthy ultrasonic check.
   - **Voltage-Matched PWM Cap & Slew Ramping**: Caps PWM at `MAX_PWM_ABS = 175` (~68% duty) so `3S 18650` (`11.1–12.6 V`) via L298N (`~2 V` drop) stays safe for `6 V` BO motors, while `ramp_pwm` forces a zero-crossing pause before reversing direction.
3. **Zero-Waste On-Demand Diagnostics (`pi/robot/hud.py`)**:
   - Binds to `127.0.0.1` by default (`--hud-token` constant-time auth + `4`-conn-per-IP `429` limit when exposed), exposes zero motor-control routes, and encodes JPEG frames **only when a `/stream` client is connected** (rate-capped at `10 FPS`).

---

## 3. Six Real-World Deployments (Where, Why & Honest Limits)

| # | Real-World Use Case | Why Meta Monkey Works Here | Honest Engineering Limitation |
| - | ------------------- | -------------------------- | ----------------------------- |
| **1** | **E-Commerce Warehouse Tote AGV** | Follows peel-and-stick green aisle lanes between storage racks; `< 20 cm` latched obstacle stop halts for workers until supervisor reset (`R`). | Single forward HC-SR04 misses low pallet forks; requires multi-zone bumper/ToF array for production aisles. |
| **2** | **Hospital Pharmacy & Lab Cart** | Optical guidance needs no floor wiring or beacons (EMC compliance is untested); dual-band tracking handles smooth corridor curves on glossy tile. | Wet floor glare requires indoor venue HSV calibration (`pi/config.json`) + fixed exposure lock. |
| **3** | **Smart Factory Assembly Cell Shuttle** | Reconfigure routes around workstations in minutes with tape instead of cutting concrete for inductive guidewires; `:8080` read-only HUD enables remote supervision. | Skid-steer pivot recovery (`RECENTRE`) pauses forward motion on sharp `>30 px` bends rather than high-speed racing. |
| **4** | **Indoor Greenhouse & Hydroponic Rover** | Tracks green floor tape along irrigation bays under changing daylight via `v4l2-ctl` manual exposure lock. | Green foliage hanging into `y=90..240` can compete with floor tape unless camera is pitched sharply downward. |
| **5** | **Campus Library / Mailroom Shuttle** | Sub-`$120` open-source hardware BOM with isolated `5 V` Pi rail + `3S` motor rail prevents Pi brownouts during frequent start/stop cycles. | `6 V` BO gearmotors limit payload to light trays (`~1–2 kg`) vs. industrial hub motors. |
| **6** | **Cold-Storage / Dark-Aisle Inspection Bot** | Featureless concrete aisles defeat visual SLAM; proposed: a small LED bar (not in the current build) plus locked HSV segmentation. | Needs LiFePO4 or heated battery pack below `0 °C` where Li-ion internal resistance rises. |
