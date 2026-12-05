## Summary
Describe what changed and why.

## Safety & Verification Checklist
- [ ] Firmware safety invariants preserved (`-1` sensor fail-safe, latched fault lockout, `<= 500 ms` watchdog)
- [ ] `pytest --cov=pi/robot` passes (`>= 90%`)
- [ ] `ruff check`, `mypy`, `bandit` pass with 0 errors
- [ ] `g++` Arduino C++ firmware tests & `cppcheck` pass
- [ ] `node --test tests/test_sim_core.mjs` passes (regenerate parity vectors if control logic changed)
- [ ] Flagged any `.ino` change as **needs hardware verification before flashing**
