# Requirement Traceability

| Problem / requirement | Implementation | Automated evidence | Still needs hardware |
| --- | --- | --- | --- |
| Follow coloured tape that IR arrays struggle with | `pi/robot/vision.py` | `test_green_go.py`, `tests/benchmark.py` (synthetic) | Real floor, glare, lighting |
| Work with webcams that ignore the requested resolution | `VisionTracker.detect` | `test_oversized_camera_frames_are_scaled_not_cropped` | Your camera model |
| Ignore stray green reflections | `band_cx` largest component | `test_find_tape_ignores_stray_reflection` | Real reflections |
| Stop and recentre on drift | `pi/robot/control.py`, `main.run_loop` | `test_controller_run_loop_branches`, `test_no_wheel_stalls_when_resuming_after_a_pivot` | Pivot angle per nudge |
| Obstacle under 20 cm latches until `R` | `robot_slave.ino` | `test_arduino_firmware.cpp`, `test_firmware_in_loop.py` | Stopping distance |
| Unplugged sensor never reads as clear | `readCm`, `updateSafetyFromPing` | same as above | Physical unplug test |
| Motors stop if the Pi hangs | 500 ms pulse watchdog | `test_arduino_firmware.cpp` | USB pull test |
| Stale camera frames stop motion | monotonic frame age check | `test_stale_frame_stops_even_if_wall_clock_steps_backwards` | Camera pull test |
| Diagnostics stay private by default | `pi/robot/hud.py` | HUD tests in `test_green_go.py`, `test_regressions.py` | LAN review |
| Simulator behaves like the controller | `web/sim-core.js` | `test_sim_core.mjs`, `test_parity.py` | Not applicable (software only) |
| Accessible showcase | `web/` | `test_web_accessibility.py` | Screen-reader pass |

The simulator covers the state machine, PWM limits and latching. It does not model PID integral/derivative terms,
the two-frame confirmation, line-gap grace or the recentre timeout.
