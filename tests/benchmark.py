"""
Reproducible vision, HUD rendering, and lateral-error accuracy benchmarks
for the 4WD Green Line Following Robot (pi/green_go.py).
"""
import argparse
import pathlib
import statistics
import sys
import time

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "pi"))

import green_go  # noqa: E402


def make_frame(tape_cx=None, noise_std=0.0, bg_val=230):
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


def run_latency_benchmark(iterations=500):
    frames = [
        make_frame(green_go.W // 2 + offset)
        for offset in (-80, -35, 0, 35, 80)
    ]

    # Warm-up
    for f in frames:
        green_go.find_tape(f)

    vision_times_ms = []
    hud_times_ms = []
    for i in range(iterations):
        frame = frames[i % len(frames)]
        t0 = time.perf_counter()
        found, err, mask = green_go.find_tape(frame)
        t1 = time.perf_counter()
        vision_times_ms.append((t1 - t0) * 1000.0)

        green_go.STATE.update(
            {
                "frame": frame,
                "mask": mask,
                "err": err,
                "status": "ON TAPE - FORWARD" if found else "NO GREEN - STOPPED",
                "dist": 85,
            }
        )
        t2 = time.perf_counter()
        jpg = green_go.render()
        t3 = time.perf_counter()
        assert jpg is not None
        hud_times_ms.append((t3 - t2) * 1000.0)

    def summarize(samples):
        s = sorted(samples)
        p95 = s[int(0.95 * (len(s) - 1))]
        mean = statistics.mean(samples)
        return {
            "mean_ms": mean,
            "median_ms": statistics.median(samples),
            "p95_ms": p95,
            "max_fps": 1000.0 / mean if mean > 0 else 0.0,
        }

    return summarize(vision_times_ms), summarize(hud_times_ms)


def run_accuracy_benchmark():
    offsets = [-110, -80, -50, -30, -15, 0, 15, 30, 50, 80, 110]
    rows = []
    for off in offsets:
        frame = make_frame(green_go.W // 2 + off, noise_std=6.0, bg_val=215)
        found, err, _ = green_go.find_tape(frame)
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


def main():
    ap = argparse.ArgumentParser(description="Benchmark vision pipeline and HUD latency")
    ap.add_argument("--iterations", type=int, default=400)
    args = ap.parse_args()

    vis, hud = run_latency_benchmark(args.iterations)
    acc_rows = run_accuracy_benchmark()

    max_abs_err = max(r["abs_err_px"] for r in acc_rows)
    all_found = all(r["found"] for r in acc_rows)
    all_modes_ok = all(r["mode_match"] for r in acc_rows)

    print(f"BENCHMARK_ITERATIONS={args.iterations}")
    print(
        f"VISION_ONLY: mean={vis['mean_ms']:.3f} ms | median={vis['median_ms']:.3f} ms | "
        f"p95={vis['p95_ms']:.3f} ms | throughput={vis['max_fps']:.1f} FPS"
    )
    print(
        f"HUD_JPEG_ENCODE: mean={hud['mean_ms']:.3f} ms | median={hud['median_ms']:.3f} ms | "
        f"p95={hud['p95_ms']:.3f} ms | throughput={hud['max_fps']:.1f} FPS"
    )
    combined_ms = vis["mean_ms"] + hud["mean_ms"]
    print(
        f"COMBINED_PIPELINE: mean={combined_ms:.3f} ms | throughput={1000.0 / combined_ms:.1f} FPS"
    )
    print(
        f"TRACKING_ACCURACY: all_detected={all_found} | all_fsm_modes_correct={all_modes_ok} | "
        f"max_centroid_error={max_abs_err:.2f} px"
    )
    print("\nOFFSET_SWEEP:")
    for r in acc_rows:
        print(
            f"  true={r['true_err_px']:+4d}px -> measured={r['measured_err_px']:+6.2f}px "
            f"(diff={r['abs_err_px']:.2f}px, mode={r['mode']}, ok={r['mode_match']})"
        )

    assert all_found, "Failed to detect synthetic green tape across offset sweep"
    assert all_modes_ok, "FSM mode mismatch across offset sweep"
    assert max_abs_err <= 2.5, f"Centroid error too high: {max_abs_err}"


if __name__ == "__main__":
    main()
