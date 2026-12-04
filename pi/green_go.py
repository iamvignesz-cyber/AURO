#!/usr/bin/env python3
"""
4WD Green Line Following Robot — Raspberry Pi Vision & Control Loop.

Features:
- Configurable HSV thresholds, PID gains, and PWM safety limits (pi/config.json)
- Connected-component green-tape centroid tracking (rejects stray reflections)
- Dual-band lookahead error (near y=170..240 + far y=90..170) with confidence metric
- PID steering + PWM slew-rate limiting + timed RECENTRE pivot recovery
- Fail-safe stop on camera stall, serial disconnect, latched Arduino obstacle/sensor fault
- Localhost-bound MJPEG + JSON telemetry HUD (:8080) with optional Bearer/query token
"""
import argparse
import glob
import hmac
import json
import os
import pathlib
import sys
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

try:
    import serial
except ImportError:  # Allow --dry-run vision tests without pyserial installed
    serial = None

DEFAULT_CONFIG_PATH = pathlib.Path(__file__).resolve().with_name("config.json")


def load_config(path=None):
    """Load robot vision and control parameters from JSON config."""
    cfg_path = pathlib.Path(path) if path else DEFAULT_CONFIG_PATH
    with open(cfg_path, "r", encoding="utf-8") as fh:
        return json.load(fh)


CFG = load_config()

# Module-level constants kept in sync for tests/benchmarks and direct overrides
GREEN_LO = np.array(CFG["green_lo"], dtype=np.uint8)
GREEN_HI = np.array(CFG["green_hi"], dtype=np.uint8)
W, H = int(CFG["width"]), int(CFG["height"])
NEAR_TOP, NEAR_BOT = int(CFG["near_top"]), int(CFG["near_bot"])
FAR_TOP, FAR_BOT = int(CFG["far_top"]), int(CFG["far_bot"])
MIN_PIXELS = int(CFG["min_pixels"])
BAND_MIN = int(CFG["band_min_area"])
CENTER_OFFSET = float(CFG["center_offset"])

OUT_TOL = float(CFG["out_tol_px"])
IN_TOL = float(CFG["in_tol_px"])
FORWARD_PWM = int(CFG["forward_pwm"])
MAX_PWM = int(CFG["max_pwm"])
MIN_PWM = int(CFG["min_pwm"])
PIVOT_PWM = int(CFG["pivot_pwm"])
MAX_PWM_STEP = int(CFG["max_pwm_step"])
STEER_GAIN = float(CFG["pid"]["kp"])
SETTLE_S = float(CFG["settle_s"])
RECENTRE_TIMEOUT_S = float(CFG["recentre_timeout_s"])
LINE_LOSS_GRACE = int(CFG["line_loss_grace_frames"])
STOP_CM = int(CFG["stop_cm"])
CMD_MS = int(CFG["cmd_ms"])
FRAME_TIMEOUT_S = float(CFG["frame_timeout_s"])
WEB_HOST = str(CFG["web_host"])
WEB_PORT = int(CFG["web_port"])

MORPH_KERNEL = np.ones((3, 3), np.uint8)

STATE = {
    "frame": None,
    "mask": None,
    "err": 0.0,
    "confidence": 0.0,
    "status": "starting",
    "dist": -1,
    "fault": "OK",
    "pwm_l": 0,
    "pwm_r": 0,
    "connected": False,
}


class Cam:
    """Threaded OpenCV camera reader keeping only the latest captured frame."""

    def __init__(self, src):
        use_v4l2 = isinstance(src, int) and sys.platform.startswith("linux")
        self.cap = cv2.VideoCapture(src, cv2.CAP_V4L2) if use_v4l2 else cv2.VideoCapture(src)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            sys.exit("Camera not found.")
        self.frame, self.stamp, self.ok = None, 0.0, True
        self.lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.ok:
            r, f = self.cap.read()
            if r and f is not None:
                with self.lock:
                    self.frame, self.stamp = f, time.time()
            else:
                time.sleep(0.05)

    def read(self):
        with self.lock:
            if self.frame is None:
                return None, 0.0
            return self.frame.copy(), self.stamp

    def close(self):
        self.ok = False
        time.sleep(0.1)
        self.cap.release()


def clamp_pwm(v):
    """Clamp motor PWM to [-MAX_PWM, MAX_PWM] and enforce MIN_PWM deadzone for non-zero speeds."""
    v = int(max(-MAX_PWM, min(MAX_PWM, round(v))))
    if v == 0:
        return 0
    return v if abs(v) >= MIN_PWM else (MIN_PWM if v > 0 else -MIN_PWM)


def ramp_pwm(prev_pwm, target_pwm, max_step=MAX_PWM_STEP):
    """Limit PWM slew rate and step through zero before reversing motor direction."""
    if target_pwm == 0:
        return 0
    if prev_pwm != 0 and (prev_pwm > 0) != (target_pwm > 0):
        return 0
    delta = target_pwm - prev_pwm
    if abs(delta) <= max_step:
        return clamp_pwm(target_pwm)
    stepped = prev_pwm + (max_step if delta > 0 else -max_step)
    return clamp_pwm(stepped)


class PidController:
    """Discrete PID controller with anti-windup integral clamping."""

    def __init__(self, kp, ki, kd, integral_limit=180.0):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.integral_limit = float(integral_limit)
        self.integral = 0.0
        self.prev_err = None

    def reset(self):
        self.integral = 0.0
        self.prev_err = None

    def update(self, err, dt=0.033):
        dt = max(0.005, min(0.25, float(dt)))
        self.integral = max(
            -self.integral_limit,
            min(self.integral_limit, self.integral + err * dt),
        )
        deriv = 0.0 if self.prev_err is None else (err - self.prev_err) / dt
        self.prev_err = err
        return self.kp * err + self.ki * self.integral + self.kd * deriv


class Uno:
    """115200-baud USB serial client for the Arduino Uno motor & ultrasonic safety slave."""

    def __init__(self, port="auto"):
        if serial is None:
            sys.exit("pyserial is not installed. Run: pip install -r pi/requirements.txt (or use --dry-run).")
        ports = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")) if port == "auto" else [port]
        if not ports:
            sys.exit("Arduino not found. Check the USB cable (or run with --dry-run for vision testing).")
        self.ser = serial.Serial(ports[0], 115200, timeout=0.02)
        time.sleep(2.2)
        self.ser.reset_input_buffer()
        self.ser.write(b"P\n")
        reply = self.ser.readline().decode(errors="ignore").strip()
        print("[Arduino]", ports[0], "reply:", reply)
        self.dist = 200
        self.fault_state = "OK"
        self.connected = True

    def _safe_write(self, payload):
        if not self.connected:
            return False
        try:
            self.ser.write(payload)
            return True
        except (OSError, Exception):
            self.connected = False
            self.fault_state = "SERIAL_DISCONNECTED"
            return False

    def move(self, l, r, ms=CMD_MS):
        ms = max(1, min(500, int(ms)))
        self._safe_write(f"M,{clamp_pwm(l)},{clamp_pwm(r)},{ms}\n".encode())

    def stop(self):
        self._safe_write(b"S\n")

    def estop(self):
        self._safe_write(b"E\n")
        self.fault_state = "FAULT_ESTOP"

    def reset_fault(self):
        if not self._safe_write(b"R\n"):
            return False
        try:
            reply = self.ser.readline().decode(errors="ignore").strip()
            if reply.startswith("OK,RESET"):
                self.fault_state = "OK"
                return True
        except (OSError, Exception):
            self.connected = False
            self.fault_state = "SERIAL_DISCONNECTED"
        return False

    def poll(self):
        if not self._safe_write(b"D\n"):
            return
        try:
            n_bytes = max(200, getattr(self.ser, "in_waiting", 0))
            for line in self.ser.read(n_bytes).decode(errors="ignore").splitlines():
                if line.startswith("D,"):
                    parts = line.split(",")
                    try:
                        self.dist = int(parts[1])
                    except (IndexError, ValueError):
                        pass
                    if len(parts) >= 3 and parts[2].strip():
                        self.fault_state = parts[2].strip()
                elif line.startswith("ERR,LATCHED,"):
                    self.fault_state = line.split(",", 2)[2].strip()
        except (OSError, Exception):
            self.connected = False
            self.fault_state = "SERIAL_DISCONNECTED"

    def close(self):
        try:
            self.stop()
        except Exception:
            pass
        finally:
            try:
                self.ser.close()
            except Exception:
                pass


class DummyUno:
    """No-op Arduino stub for --dry-run vision & HSV mask calibration without hardware."""

    def __init__(self):
        self.dist = 200
        self.fault_state = "OK"
        self.connected = True
        print("[Arduino] --dry-run enabled (serial motor output disabled)")

    def move(self, l, r, ms=CMD_MS):
        pass

    def stop(self):
        pass

    def estop(self):
        self.fault_state = "FAULT_ESTOP"

    def reset_fault(self):
        self.fault_state = "OK"
        return True

    def poll(self):
        pass

    def close(self):
        pass


def band_cx(mask, top, bot, min_area=BAND_MIN):
    """Return (cx, area) of the largest connected green component in mask[top:bot], or (None, 0)."""
    m = mask[top:bot, :]
    nz = cv2.countNonZero(m)
    if nz < min_area:
        return None, 0
    num_labels, _, stats, centroids = cv2.connectedComponentsWithStats(m, connectivity=8)
    if num_labels <= 1:
        return None, 0
    best_label = -1
    best_area = 0
    for lbl in range(1, num_labels):
        area = int(stats[lbl, cv2.CC_STAT_AREA])
        if area >= min_area and area > best_area:
            best_area = area
            best_label = lbl
    if best_label < 0:
        return None, 0
    return float(centroids[best_label][0]), best_area


def find_tape_detailed(frame):
    """Return (found, error_px, mask, confidence) using connected-component dual-band tracking."""
    if frame is None or frame.size == 0:
        return False, 0.0, None, 0.0
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, GREEN_LO, GREEN_HI)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, MORPH_KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, MORPH_KERNEL, iterations=2)
    roi_nz = cv2.countNonZero(mask[FAR_TOP:NEAR_BOT, :])
    if roi_nz < MIN_PIXELS:
        return False, 0.0, mask, 0.0

    near_cx, near_area = band_cx(mask, NEAR_TOP, NEAR_BOT, BAND_MIN)
    far_cx, far_area = band_cx(mask, FAR_TOP, FAR_BOT, BAND_MIN)
    if near_cx is None and far_cx is None:
        return False, 0.0, mask, 0.0

    both_bands = near_cx is not None and far_cx is not None
    if near_cx is None:
        near_cx = far_cx
    if far_cx is None:
        far_cx = near_cx

    err = 0.6 * (near_cx - W / 2.0) + 0.4 * (far_cx - W / 2.0) - CENTER_OFFSET
    # Confidence reflects component dominance vs ROI noise + dual-band consistency
    dominance = min(1.0, (near_area + far_area) / max(1.0, float(roi_nz)))
    band_factor = 1.0 if both_bands else 0.65
    confidence = round(max(0.0, min(1.0, dominance * band_factor)), 2)
    return True, float(err), mask, confidence


def find_tape(frame):
    """Return (found, error_px, mask). error > 0 means the tape is to the right."""
    found, err, mask, _ = find_tape_detailed(frame)
    return found, err, mask


def step_fsm(mode, green_count, err, recentre_elapsed, steer_corr=None):
    """Compute next (mode, action, status, extra_sleep_s) from current vision state."""
    if green_count < 2:
        return "GO", ("STOP",), "NO GREEN - STOPPED", 0.0
    if mode == "GO":
        if abs(err) > OUT_TOL:
            return "RECENTRE", ("STOP",), f"OFF CENTRE error={err:+.0f} - STOP", 0.0
        corr = (STEER_GAIN * err) if steer_corr is None else float(steer_corr)
        return (
            "GO",
            ("MOVE", FORWARD_PWM + corr, FORWARD_PWM - corr, CMD_MS),
            f"ON TAPE - FORWARD error={err:+.0f}",
            0.0,
        )
    if abs(err) <= IN_TOL:
        return "GO", None, f"CENTRED error={err:+.0f} - RESUMING", 0.0
    if recentre_elapsed > RECENTRE_TIMEOUT_S:
        return "RECENTRE", ("STOP",), "CANNOT RECENTRE - STOPPED", 0.0
    d = 1 if err > 0 else -1
    ms = int(min(100, 35 + 0.8 * abs(err)))
    return (
        "RECENTRE",
        ("MOVE", PIVOT_PWM * d, -PIVOT_PWM * d, ms),
        f"NUDGE error={err:+.0f} {'right' if d > 0 else 'left'}",
        ms / 1000.0 + SETTLE_S,
    )


# ---------------- live view ----------------
def render():
    """Compose side-by-side camera + green mask HUD image and encode as JPEG bytes."""
    f = STATE["frame"]
    if f is None:
        return None
    left = cv2.resize(f, (W, H))
    cv2.line(left, (W // 2, 0), (W // 2, H), (255, 255, 0), 1)
    for y in (FAR_TOP, NEAR_TOP, NEAR_BOT - 1):
        cv2.line(left, (0, y), (W, y), (0, 200, 255), 1)
    m = STATE["mask"]
    right = cv2.cvtColor(cv2.resize(m, (W, H)), cv2.COLOR_GRAY2BGR) if m is not None else np.zeros_like(left)
    img = np.hstack([left, right])
    cv2.putText(img, STATE["status"][:58], (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
    cv2.putText(
        img,
        f"err={STATE['err']:+.0f}px  conf={STATE['confidence']:.2f}  dist={STATE['dist']}cm  {STATE['fault']}",
        (4, H - 8),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.44,
        (0, 255, 255),
        1,
    )
    ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 60])
    return jpg.tobytes() if ok else None


class Handler(BaseHTTPRequestHandler):
    """Read-only HTTP server handler for HUD (/), MJPEG stream (/stream), and telemetry (/status.json)."""

    auth_token = None

    def log_message(self, *a):
        pass

    def _send_common_headers(self):
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cache-Control", "no-store")

    def _is_authorized(self):
        if not self.auth_token:
            return True
        hdr = self.headers.get("Authorization", "")
        if hdr.startswith("Bearer ") and hmac.compare_digest(hdr[7:], self.auth_token):
            return True
        q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
        tok = q.get("token", [""])[0]
        return bool(tok) and hmac.compare_digest(tok, self.auth_token)

    def do_GET(self):
        if not self._is_authorized():
            self.send_response(401)
            self._send_common_headers()
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.end_headers()
            self.wfile.write(b"Unauthorized")
            return

        path = urllib.parse.urlparse(self.path).path
        if path == "/stream":
            self.send_response(200)
            self._send_common_headers()
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                while True:
                    jpg = render()
                    if jpg:
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(jpg)).encode()
                            + b"\r\n\r\n"
                            + jpg
                            + b"\r\n"
                        )
                        self.wfile.flush()
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
        elif path == "/status.json":
            payload = json.dumps(
                {
                    "status": STATE["status"],
                    "err": round(STATE["err"], 2),
                    "confidence": STATE["confidence"],
                    "dist_cm": STATE["dist"],
                    "fault": STATE["fault"],
                    "pwm_l": STATE["pwm_l"],
                    "pwm_r": STATE["pwm_r"],
                    "connected": STATE["connected"],
                }
            ).encode("utf-8")
            self.send_response(200)
            self._send_common_headers()
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.end_headers()
            self.wfile.write(payload)
        elif path in ("/", "/index.html"):
            page = (
                b"<html><body style='background:#111;color:#eee;text-align:center;font-family:sans-serif'>"
                b"<h3>4WD Green Line Robot - Read-Only Live HUD (camera | green mask)</h3>"
                b"<img src='/stream' alt='Live robot camera and green HSV mask' style='width:95%;max-width:960px'></body></html>"
            )
            self.send_response(200)
            self._send_common_headers()
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(page)
        else:
            self.send_response(404)
            self._send_common_headers()
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.end_headers()
            self.wfile.write(b"Not found")


def start_web(port, host=WEB_HOST, token=None):
    """Start daemon HTTP server for read-only live HUD diagnostics."""
    Handler.auth_token = token
    ThreadingHTTPServer.daemon_threads = True
    srv = ThreadingHTTPServer((host, port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"Live view: http://{host}:{port}", flush=True)


# ---------------- main ----------------
def main():
    """Run vision tracking, PID control loop, Arduino serial safety, and live HTTP HUD."""
    ap = argparse.ArgumentParser(description="4WD Green Line Follower Robot controller")
    ap.add_argument("--config", default=None, help="Path to JSON config (default: pi/config.json)")
    ap.add_argument("--camera", default="0", help="Camera index or V4L2 device path (default: 0)")
    ap.add_argument("--port", default="auto", help="Arduino serial port or 'auto'")
    ap.add_argument("--host", default=WEB_HOST, help="HTTP HUD bind host (default: 127.0.0.1)")
    ap.add_argument("--web", type=int, default=WEB_PORT, help="MJPEG live-view HTTP port (default: 8080)")
    ap.add_argument("--token", default=os.environ.get("HUD_TOKEN"), help="Optional auth token for HTTP HUD")
    ap.add_argument("--dry-run", action="store_true", help="Run vision + live view without an Arduino connected")
    a = ap.parse_args()

    cfg = load_config(a.config) if a.config else CFG
    pid_cfg = cfg["pid"]
    pid = PidController(pid_cfg["kp"], pid_cfg["ki"], pid_cfg["kd"], pid_cfg["integral_limit"])
    src = int(a.camera) if a.camera.isdigit() else a.camera

    uno = DummyUno() if a.dry_run else Uno(a.port)
    try:
        cam = Cam(src)
    except SystemExit:
        uno.close()
        raise
    start_web(a.web, host=a.host, token=a.token)
    print("Running. Ctrl+C to stop.", flush=True)

    mode, recentre_start = "GO", 0.0
    green_count, miss_streak, last_stamp = 0, 0, 0.0
    prev_l, prev_r = 0, 0
    t_poll = t_print = 0.0
    status = "starting"
    last_tag = ""

    try:
        while True:
            now = time.time()
            frame, stamp = cam.read()
            if now - t_poll > 0.12:
                uno.poll()
                t_poll = now
            if frame is not None:
                STATE["frame"] = frame
            STATE["dist"] = uno.dist
            STATE["fault"] = uno.fault_state
            STATE["connected"] = uno.connected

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
            elif frame is None or now - stamp > FRAME_TIMEOUT_S:
                uno.stop()
                prev_l = prev_r = 0
                green_count = 0
                mode = "GO"
                pid.reset()
                status = "NO FRAME from camera - STOPPED"
            elif uno.dist < 0 or uno.dist < STOP_CM:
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
                found, err, mask, conf = find_tape_detailed(frame)
                STATE["mask"], STATE["err"], STATE["confidence"] = mask, err, conf

                if found:
                    green_count += 1
                    miss_streak = 0
                else:
                    miss_streak += 1
                    if green_count >= 2 and miss_streak <= LINE_LOSS_GRACE:
                        # Hold brief 1-2 frame occlusion safely at zero steering bias before full halt
                        uno.stop()
                        prev_l = prev_r = 0
                        status = f"LINE GAP ({miss_streak}/{LINE_LOSS_GRACE}) - HOLD"
                        STATE["status"] = status
                        STATE["pwm_l"], STATE["pwm_r"] = 0, 0
                        time.sleep(0.01)
                        continue
                    green_count = 0

                prev_mode = mode
                steer_corr = pid.update(err, dt) if (mode == "GO" and green_count >= 2) else 0.0
                if mode != "GO":
                    pid.reset()
                mode, action, status, extra_sleep = step_fsm(mode, green_count, err, now - recentre_start, steer_corr)
                if prev_mode == "GO" and mode == "RECENTRE":
                    recentre_start = now
                    pid.reset()

                if action is not None:
                    if action[0] == "STOP":
                        uno.stop()
                        prev_l = prev_r = 0
                    else:
                        prev_l = ramp_pwm(prev_l, action[1])
                        prev_r = ramp_pwm(prev_r, action[2])
                        uno.move(prev_l, prev_r, action[3])
                STATE["pwm_l"], STATE["pwm_r"] = prev_l, prev_r

                if extra_sleep > 0.0:
                    STATE["status"] = status
                    print(f"{status}  dist={uno.dist}cm", flush=True)
                    time.sleep(extra_sleep)
                    continue

            STATE["pwm_l"], STATE["pwm_r"] = prev_l, prev_r
            STATE["status"] = status
            tag = status.split(" error=")[0]
            if tag != last_tag or now - t_print > 0.3:
                print(f"{status}  dist={uno.dist}cm", flush=True)
                t_print = now
                last_tag = tag
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        uno.close()
        cam.close()
        print("Stopped.")


if __name__ == "__main__":
    main()
