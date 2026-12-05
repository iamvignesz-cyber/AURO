"""Main controller loop combining Cam, VisionTracker, PidController, Uno, and HudServer."""
from __future__ import annotations

import argparse
import logging
import os
import signal
import sys
import threading
import time
from typing import Any, Sequence

import cv2
import numpy as np
from numpy.typing import NDArray

from robot.config import RobotConfig, load_config, validate_camera_source
from robot.control import PidController, ramp_pwm, step_fsm
from robot.hud import HudHandler, start_hud_server, update_state
from robot.serial_link import DummyUno, Uno
from robot.vision import VisionTracker

LOG = logging.getLogger("robot.main")


class Cam:
    """Threaded OpenCV camera reader retaining only the newest frame."""

    def __init__(self, src: int | str, width: int = 320, height: int = 240) -> None:
        use_v4l2 = isinstance(src, int) and sys.platform.startswith("linux")
        self.cap = cv2.VideoCapture(src, cv2.CAP_V4L2) if use_v4l2 else cv2.VideoCapture(src)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))  # type: ignore[attr-defined]
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            sys.exit("Camera not found.")
        self.frame: NDArray[np.uint8] | None = None
        self.stamp: float = 0.0
        self.ok: bool = True
        self.lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while self.ok:
            ret, frame = self.cap.read()
            if ret and frame is not None:
                arr = np.asarray(frame, dtype=np.uint8)
                with self.lock:
                    self.frame, self.stamp = arr, time.monotonic()
            else:
                time.sleep(0.05)

    def read(self) -> tuple[NDArray[np.uint8] | None, float]:
        """Return latest frame copy and capture timestamp, or (None, 0.0)."""
        with self.lock:
            if self.frame is None:
                return None, 0.0
            return self.frame.copy(), self.stamp

    def read_if_new(self, last_stamp: float) -> tuple[NDArray[np.uint8] | None, float, bool]:
        """Return (frame_ref, stamp, is_new) without copying when no new frame has arrived."""
        with self.lock:
            if self.frame is None:
                return None, 0.0, False
            if self.stamp == last_stamp:
                return self.frame, self.stamp, False
            return self.frame, self.stamp, True

    def close(self) -> None:
        """Stop capture thread and release camera handle."""
        self.ok = False
        self._thread.join(timeout=2.0)
        if self._thread.is_alive():
            # Releasing a capture that is still inside read() can crash OpenCV.
            LOG.warning("Camera thread did not stop in time; leaving release to process exit")
            return
        self.cap.release()


def parse_args(argv: Sequence[str] | None = None, default_cfg: RobotConfig | None = None) -> argparse.Namespace:
    """Parse and validate CLI arguments."""
    cfg = default_cfg or RobotConfig()
    ap = argparse.ArgumentParser(description="4WD Green Line Follower Robot controller")
    ap.add_argument("--config", default=None, help="Path to JSON config (default: pi/config.json)")
    ap.add_argument("--camera", default="0", help="Camera index or V4L2 device path (default: 0)")
    ap.add_argument("--port", default="auto", help="Arduino serial port or 'auto'")
    ap.add_argument("--host", default=cfg.web_host, help="HTTP HUD bind host (default: 127.0.0.1)")
    ap.add_argument("--web", type=int, default=cfg.web_port, help="MJPEG live-view HTTP port (default: 8080)")
    ap.add_argument(
        "--hud-token",
        "--token",
        dest="token",
        default=os.environ.get("HUD_TOKEN"),
        help="Optional Bearer/query auth token for HTTP HUD",
    )
    ap.add_argument("--dry-run", action="store_true", help="Run vision + live view without an Arduino connected")
    args = ap.parse_args(argv)
    if not (1 <= int(args.web) <= 65535):
        ap.error("--web must be between 1 and 65535")
    return args


def run_loop(
    cam: Any,
    uno: Any,
    tracker: VisionTracker,
    pid: PidController,
    cfg: RobotConfig,
    max_iterations: int | None = None,
) -> None:
    """Run main vision-to-serial safety control loop (optionally bounded for tests)."""
    mode, recentre_start = "GO", 0.0
    green_count, miss_streak, last_stamp = 0, 0, 0.0
    prev_l, prev_r = 0, 0
    t_poll = t_print = 0.0
    status = "starting"
    last_tag = ""
    iters = 0

    read_if_new = getattr(cam, "read_if_new", None)
    last_good_stamp = 0.0
    while max_iterations is None or iters < max_iterations:
        iters += 1
        now = time.monotonic()  # wall clock can jump (NTP on a Pi) and hide stale frames
        if read_if_new is not None:
            frame, stamp, _is_new = read_if_new(last_stamp)
        else:
            frame, stamp = cam.read()
        if frame is not None and stamp > 0.0:
            last_good_stamp = stamp
        if now - t_poll > 0.12:
            uno.poll()
            t_poll = now
        update_fields: dict[str, Any] = {
            "dist": uno.dist,
            "fault": uno.fault_state,
            "connected": uno.connected,
        }
        if frame is not None:
            update_fields["frame"] = frame
        update_state(**update_fields)

        if not uno.connected:
            prev_l = prev_r = 0
            green_count = 0
            mode = "GO"
            pid.reset()
            status = "SERIAL DISCONNECTED - STOPPED"
        elif uno.fault_state != "OK":
            uno.stop()
            prev_l = prev_r = 0
            green_count = 0
            mode = "GO"
            pid.reset()
            status = f"ARDUINO {uno.fault_state} - LATCHED STOP"
        elif frame is None or now - last_good_stamp > cfg.frame_timeout_s:
            uno.stop()
            prev_l = prev_r = 0
            green_count = 0
            mode = "GO"
            pid.reset()
            status = "NO FRAME from camera - STOPPED"
        elif uno.dist < 0 or uno.dist < cfg.stop_cm:
            uno.stop()
            prev_l = prev_r = 0
            green_count = 0
            mode = "GO"
            pid.reset()
            status = "SENSOR FAULT - STOPPED" if uno.dist < 0 else f"OBSTACLE {uno.dist} cm - STOPPED"
        elif stamp == last_stamp:
            time.sleep(0.005)
            continue
        else:
            dt = 0.033 if last_stamp == 0.0 else (stamp - last_stamp)
            last_stamp = stamp
            found, err, mask, conf = tracker.detect(frame, copy_full_mask=HudHandler.has_active_streams())
            update_state(mask=mask, err=err, confidence=conf)

            if found:
                green_count += 1
                miss_streak = 0
            else:
                miss_streak += 1
                if green_count >= 2 and miss_streak <= cfg.line_loss_grace_frames:
                    uno.stop()
                    prev_l = prev_r = 0
                    status = f"LINE GAP ({miss_streak}/{cfg.line_loss_grace_frames}) - HOLD"
                    update_state(status=status, pwm_l=0, pwm_r=0)
                    time.sleep(0.01)
                    continue
                green_count = 0

            prev_mode = mode
            steer_corr = pid.update(err, dt) if (mode == "GO" and green_count >= 2) else 0.0
            if mode != "GO" or green_count < 2:
                pid.reset()
            mode, action, status, extra_sleep = step_fsm(
                mode, green_count, err, now - recentre_start, steer_corr, cfg=cfg
            )
            if prev_mode == "GO" and mode == "RECENTRE":
                recentre_start = now
                pid.reset()

            if action is not None:
                if action[0] == "STOP":
                    uno.stop()
                    prev_l = prev_r = 0
                else:
                    prev_l = ramp_pwm(prev_l, action[1], cfg.max_pwm_step, cfg.min_pwm, cfg.max_pwm)
                    prev_r = ramp_pwm(prev_r, action[2], cfg.max_pwm_step, cfg.min_pwm, cfg.max_pwm)
                    uno.move(prev_l, prev_r, action[3])
            update_state(pwm_l=prev_l, pwm_r=prev_r)

            if extra_sleep > 0.0:
                # The nudge pulse expires on the Uno during this settle, so the wheels are at rest.
                # Keeping the pivot PWM would make the next ramp stall one wheel ("zero crossing").
                prev_l = prev_r = 0
                update_state(status=status)
                LOG.info("%s  dist=%dcm", status, uno.dist)
                time.sleep(extra_sleep)
                continue

        update_state(pwm_l=prev_l, pwm_r=prev_r, status=status)
        tag = status.split(" error=")[0]
        if tag != last_tag or now - t_print > 0.3:
            LOG.info("%s  dist=%dcm", status, uno.dist)
            t_print = now
            last_tag = tag
        time.sleep(0.01)


def _raise_interrupt(signum: int, frame: Any) -> None:
    """Turn SIGTERM into the same clean shutdown path as Ctrl+C."""
    raise KeyboardInterrupt


def main(argv: Sequence[str] | None = None) -> None:
    """Run vision tracking, PID control loop, Arduino serial safety, and live HTTP HUD."""
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s")
    cfg_pre = argparse.ArgumentParser(add_help=False)
    cfg_pre.add_argument("--config", default=None)
    pre_ns, _ = cfg_pre.parse_known_args(argv)
    try:
        cfg = load_config(pre_ns.config)
    except (OSError, ValueError) as exc:
        sys.exit(f"Invalid configuration: {exc}")
    args = parse_args(argv, default_cfg=cfg)
    try:
        src = validate_camera_source(args.camera)
    except ValueError as exc:
        sys.exit(str(exc))

    pid = PidController(cfg.pid.kp, cfg.pid.ki, cfg.pid.kd, cfg.pid.integral_limit)
    tracker = VisionTracker(cfg)
    uno: Uno | DummyUno = DummyUno() if args.dry_run else Uno(args.port, cfg=cfg)
    try:
        cam = Cam(src, width=cfg.width, height=cfg.height)
    except SystemExit:
        uno.close()
        raise

    try:
        srv = start_hud_server(args.web, host=args.host, token=args.token, cfg=cfg)
    except Exception:
        uno.close()
        cam.close()
        raise
    if threading.current_thread() is threading.main_thread():
        signal.signal(signal.SIGTERM, _raise_interrupt)
    LOG.info("Controller running. Press Ctrl+C to stop.")
    try:
        run_loop(cam, uno, tracker, pid, cfg)
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()
        srv.server_close()
        uno.close()
        cam.close()
        LOG.info("Stopped.")
