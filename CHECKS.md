# Verification Log (`CHECKS.md`)

Run on 2026-12-05 in a Linux sandbox (Python 3.13, OpenCV 5.0.0, Node 22) without package-install access.

| Check | Result |
| --- | --- |
| `pytest` | 46 passed, 2 skipped: `test_properties.py` (`hypothesis` not installed) and the IPv6 bind test (no IPv6 loopback) |
| Line coverage of `pi/robot` | about 93.8%, measured with a temporary `sys.monitoring` script, **not** `coverage.py` |
| `g++ -Wall -Wextra -Werror` firmware tests | 9/9 scenarios passed |
| `node --test tests/test_sim_core.mjs` | 4/4 passed |
| `ruff check pi tests` (0.16.9) | passed |
| `mypy --python-version 3.13 pi` (2.3.1) | passed; the configured 3.11 target could not parse this machine's NumPy stubs |
| `python tests/benchmark.py` (400 iterations) | vision mean 0.362 ms, HUD mean 0.383 ms, max centroid error 0.00 px (synthetic) |
| Headless Chromium, 320/375/1280 px, dark and light | simulator presets and latch/reset behaved as expected; no page errors; no horizontal overflow; scripted text-contrast scan found nothing under 4.5:1 (video, canvas, bars and hidden text excluded) |

## Not run here (run in CI or locally before relying on them)

- Property tests, `coverage.py` gate, `bandit`, `pip-audit`, `cppcheck`
- Docker image builds and the nginx configuration (no Docker daemon)
- Python 3.10, 3.11 and 3.12
- A full WCAG audit or screen-reader pass
- **Anything on physical hardware**: Pi 4 camera FPS, latency, stopping distance, battery runtime: **TO BE MEASURED ON PI 4** (`./scripts/bench_pi.sh`)
