# Contributing to Meta Monkey

1. Fork or branch from `main`.
2. Keep safety invariants intact:
   - Ultrasonic timeouts (`pulseIn == 0`) must fail safe (`-1` -> `FAULT_SENSOR`), never return a clear distance.
   - `FAULT_OBSTACLE`, `FAULT_SENSOR`, and `FAULT_ESTOP` must remain latched until an explicit `R` reset passes a healthy ping check.
   - HTTP diagnostic routes on the Pi must remain read-only and bound to `127.0.0.1` by default.
3. Run all verification checks before opening a PR:
   ```bash
   bash -n pi/cam_setup.sh
   pytest --cov=pi/robot --cov-fail-under=90
   ruff check pi tests && mypy pi && bandit -r pi -c pyproject.toml
   node --test tests/test_sim_core.mjs
   g++ -std=c++17 -Wall -Wextra -Werror tests/test_arduino_firmware.cpp -o /tmp/fw_test && /tmp/fw_test
   ```
