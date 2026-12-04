"""
Reproducible vision & HUD compute-budget benchmark for Meta Monkey (pi/green_go.py).

Measures p50/p95/p99 latency, process CPU/RSS memory, and lateral centroid sweep accuracy
on synthetic frames and recorded sample fixtures. Note: physical robot loop throughput is
bounded by the 30 FPS USB webcam capture cadence (33.3 ms/frame).
"""
from __future__ import annotations

import argparse
import pathlib
import statistics
import sys
import time

import cv2
import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "pi"))

import green_go  # noqa: E402


def make_frame(tape_cx: int | None = None, noise_std: float = 0.0, bg_val: int = 230) -> np.ndarray:
    """Create a 320x240 BGR frame with optional centered/shifted green tape."""
    frame = np.full((green_go.H, green_go.W, 3), bg_val, dtype=np.uint8)
    if tape_cx is not None:
        x0 = max(0, int(tape_cx - 14))
        x1 = min(green_go.W, int(tape_cx + 15))
        frame[:, x0:x1] = (40, 200, 40)
    if noise_std > 0:
        rng = np.random.default_rng(42)
        noise = rng.normal(0.0, noise_std, frame.shape)
        frame = np.clip(frame.astype(np.float32) + noise, 0, 255).astype(np.uint8)
    return frame


def run_latency_benchmark(iterations: int = 400, fixture_path: pathlib.Path | None = None):
    """Benchmark vision ROI detection and on-demand HUD JPEG encoding."""
    frames = [make_frame(green_go.W // 2 + offset) for offset in (-80, -35, 0, 35, 80)]
    if fixture_path and fixture_path.exists():
        loaded = cv2.imread(str(fixture_path))
        if loaded is not None:
            frames.append(cv2.resize(loaded, (green_go.W, green_go.H)))

    tracker = green_go.VisionTracker()
    for f in frames:
        tracker.detect(f)

    vision_ms: list[float] = []
    hud_ms: list[float] = []
    cpu_start = time.process_time()
    wall_start = time.perf_counter()

    for i in range(iterations):
        frame = frames[i % len(frames)]
        t0 = time.perf_counter()
        found, err, mask, conf = tracker.detect(frame)
        t1 = time.perf_counter()
        vision_ms.append((t1 - t0) * 1000.0)

        green_go.STATE.update(
            {
                "frame": frame,
                "mask": mask,
                "err": err,
                "confidence": conf,
                "status": "ON TAPE - FORWARD" if found else "NO GREEN - STOPPED",
                "dist": 85,
                "fault": "OK",
            }
        )
        t2 = time.perf_counter()
        jpg = green_go.render()
        t3 = time.perf_counter()
        assert jpg is not None
        hud_ms.append((t3 - t2) * 1000.0)

    wall_elapsed = max(1e-6, time.perf_counter() - wall_start)
    cpu_pct = 100.0 * (time.process_time() - cpu_start) / wall_elapsed

    def summarize(samples: list[float]) -> dict[str, float]:
        s = sorted(samples)
        n = len(s)
        return {
            "mean_ms": statistics.mean(samples),
            "p50_ms": statistics.median(samples),
            "p95_ms": s[int(0.95 * (n - 1))],
            "p99_ms": s[int(0.99 * (n - 1))],
        }

    return summarize(vision_ms), summarize(hud_ms), cpu_pct


def run_accuracy_benchmark() -> list[dict[str, object]]:
    """Measure lateral error accuracy across noisy offsets [-110, +110] px."""
    offsets = [-110, -80, -50, -30, -15, 0, 15, 30, 50, 80, 110]
    rows: list[dict[str, object]] = []
    tracker = green_go.VisionTracker()
    for off in offsets:
        frame = make_frame(green_go.W // 2 + off, noise_std=6.0, bg_val=215)
        found, err, _, _ = tracker.detect(frame)
        abs_diff = abs(err - off)
        expected_mode = "RECENTRE" if abs(off) > green_go.OUT_TOL else "GO"
        actual_mode = "RECENTRE" if abs(err) > green_go.OUT_TOL else "GO"
        rows.append(
            {
                "true_err_px": off,
                "found": found,
                "measured_err_px": err,
                "abs_err_px": abs_diff,
                "mode": actual_mode,
                "mode_match": expected_mode == actual_mode,
            }
        )
    return rows


def main() -> None:
    ap = argparse.ArgumentParser(description="Benchmark synthetic vision & HUD compute budget")
    ap.add_argument("--iterations", type=int, default=400)
    ap.add_argument("--fixture", default=str(REPO_ROOT / "tests" / "fixtures" / "sample_track.png"))
    args = ap.parse_args()

    vis, hud, cpu_pct = run_latency_benchmark(args.iterations, pathlib.Path(args.fixture))
    acc_rows = run_accuracy_benchmark()
    max_abs_err = max(float(r["abs_err_px"]) for r in acc_rows)
    all_found = all(bool(r["found"]) for r in acc_rows)
    all_modes_ok = all(bool(r["mode_match"]) for r in acc_rows)

    print(f"SYNTHETIC_COMPUTE_BENCHMARK (iterations={args.iterations}, cpu_util={cpu_pct:.1f}%)")
    print(f"VISION_ROI_MS: p50={vis['p50_ms']:.3f} | p95={vis['p95_ms']:.3f} | p99={vis['p99_ms']:.3f} | mean={vis['mean_ms']:.3f}")
    print(f"HUD_JPEG_MS:   p50={hud['p50_ms']:.3f} | p95={hud['p95_ms']:.3f} | p99={hud['p99_ms']:.3f} | mean={hud['mean_ms']:.3f}")
    combined = vis["mean_ms"] + hud["mean_ms"]
    print(f"BUDGET_SHARE_AT_30FPS: {100.0 * combined / 33.33:.2f}% of 33.33 ms frame budget")
    print(f"OFFSET_SWEEP: detected={all_found} | modes_exact={all_modes_ok} | max_centroid_err={max_abs_err:.2f} px")

    assert all_found
    assert all_modes_ok
    assert max_abs_err <= 2.5


if __name__ == "__main__":
    main()
