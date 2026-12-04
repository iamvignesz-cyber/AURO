#!/usr/bin/env python3
"""
4WD Green Line Following Robot — Raspberry Pi Vision & Control Loop.

Follows green tape using HSV thresholding and dual-band centroid tracking.
Off centre -> stop, tiny pivot nudges, resume.
No green / obstacle (< 20 cm) / missing camera frame -> immediate stop.
"""
import argparse
import glob
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

try:
    import serial
except ImportError:  # Allow --dry-run vision tests without pyserial installed
    serial = None

# ---------------- SETTINGS ----------------
GREEN_LO = np.array([35, 55, 45])     # check the mask in the live view, adjust if needed
GREEN_HI = np.array([95, 255, 255])
W, H = 320, 240
NEAR_TOP, NEAR_BOT = 170, 240
FAR_TOP, FAR_BOT = 90, 170
MIN_PIXELS = 300
BAND_MIN = 60
CENTER_OFFSET = 0       # error value you see when the robot is truly centred on the tape

OUT_TOL = 30            # px: drift bigger than this -> stop and recentre
IN_TOL = 15             # px: inside this -> go forward again
FORWARD_PWM = 150
STEER_GAIN = 0.12       # slight proportional steering while driving
PIVOT_PWM = 135         # 4WD skid-steer nudge speed (stay above motor stall point ~130)
SETTLE_S = 0.35         # wait after each nudge so the camera sees the result
RECENTRE_TIMEOUT_S = 12.0
MIN_PWM = 130
STOP_CM = 20
CMD_MS = 200
FRAME_TIMEOUT_S = 0.5
WEB_PORT = 8080
MORPH_KERNEL = np.ones((3, 3), np.uint8)
# ------------------------------------------

STATE = {"frame": None, "mask": None, "err": 0.0, "status": "starting", "dist": 0}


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
    """Clamp motor PWM to [-255, 255] and enforce MIN_PWM deadzone for non-zero speeds."""
    v = int(max(-255, min(255, v)))
    if v == 0:
        return 0
    return v if abs(v) >= MIN_PWM else (MIN_PWM if v > 0 else -MIN_PWM)


class Uno:
    """115200-baud USB serial client for the Arduino Uno motor & ultrasonic slave."""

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
        print("[Arduino]", ports[0], "reply:", self.ser.readline().decode(errors="ignore").strip())
        self.dist = 200

    def move(self, l, r, ms=CMD_MS):
        self.ser.write(f"M,{clamp_pwm(l)},{clamp_pwm(r)},{int(ms)}\n".encode())

    def stop(self):
        self.ser.write(b"S\n")

    def poll(self):
        self.ser.write(b"D\n")
        n_bytes = max(200, getattr(self.ser, "in_waiting", 0))
        for line in self.ser.read(n_bytes).decode(errors="ignore").splitlines():
            if line.startswith("D,"):
                try:
                    self.dist = int(line[2:])
                except ValueError:
                    pass

    def close(self):
        try:
            self.stop()
        except Exception:
            pass
        finally:
            self.ser.close()


class DummyUno:
    """No-op Arduino stub for --dry-run vision & HSV mask calibration without hardware."""

    def __init__(self):
        self.dist = 200
        print("[Arduino] --dry-run enabled (serial motor output disabled)")

    def move(self, l, r, ms=CMD_MS):
        pass

    def stop(self):
        pass

    def poll(self):
        pass

    def close(self):
        pass


def band_cx(mask, top, bot):
    """Return horizontal midpoint (px) of green tape in mask[top:bot], or None."""
    m = mask[top:bot, :]
    if cv2.countNonZero(m) < BAND_MIN:
        return None
    cols = np.where(m.sum(axis=0) > (bot - top) * 255 * 0.3)[0]
    if len(cols) < 8:
        return None
    return (cols[0] + cols[-1]) / 2.0          # midpoint of the tape's outer edges


def find_tape(frame):
    """Return (found, error_px, mask). error > 0 means the tape is to the right."""
    if frame is None or frame.size == 0:
        return False, 0.0, None
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, GREEN_LO, GREEN_HI)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, MORPH_KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, MORPH_KERNEL, iterations=2)
    if cv2.countNonZero(mask[FAR_TOP:NEAR_BOT, :]) < MIN_PIXELS:
        return False, 0.0, mask
    near = band_cx(mask, NEAR_TOP, NEAR_BOT)
    far = band_cx(mask, FAR_TOP, FAR_BOT)
    if near is None and far is None:
        return False, 0.0, mask
    if near is None:
        near = far
    if far is None:
        far = near
    err = 0.6 * (near - W / 2) + 0.4 * (far - W / 2) - CENTER_OFFSET
    return True, err, mask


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
        f"err={STATE['err']:+.0f}px  dist={STATE['dist']}cm",
        (4, H - 8),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (0, 255, 255),
        1,
    )
    ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 60])
    return jpg.tobytes() if ok else None


class Handler(BaseHTTPRequestHandler):
    """HTTP server handler for the live HUD page (/) and MJPEG stream (/stream)."""

    def log_message(self, *a):
        pass

    def _send_common_headers(self):
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cache-Control", "no-store")

    def do_GET(self):
        if self.path.startswith("/stream"):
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
        elif self.path in ("/", "/index.html"):
            page = (
                b"<html><body style='background:#111;color:#eee;text-align:center;font-family:sans-serif'>"
                b"<h3>4WD Green Line Robot - Live View (camera | green mask)</h3>"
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


def start_web(port, host="0.0.0.0"):
    """Start daemon HTTP server for live HUD diagnostics."""
    ThreadingHTTPServer.daemon_threads = True
    srv = ThreadingHTTPServer((host, port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"Live view: http://{host}:{port}", flush=True)


def step_fsm(mode, green_count, err, recentre_elapsed):
    """Compute next (mode, action, status, extra_sleep_s) from current vision state."""
    if green_count < 2:
        return "GO", ("STOP",), "NO GREEN - STOPPED", 0.0
    if mode == "GO":
        if abs(err) > OUT_TOL:
            return "RECENTRE", ("STOP",), f"OFF CENTRE error={err:+.0f} - STOP", 0.0
        corr = STEER_GAIN * err
        return "GO", ("MOVE", FORWARD_PWM + corr, FORWARD_PWM - corr, CMD_MS), f"ON TAPE - FORWARD error={err:+.0f}", 0.0
    if abs(err) <= IN_TOL:
        return "GO", None, f"CENTRED error={err:+.0f} - RESUMING", 0.0
    if recentre_elapsed > RECENTRE_TIMEOUT_S:
        return "RECENTRE", ("STOP",), "CANNOT RECENTRE - STOPPED", 0.0
    d = 1 if err > 0 else -1
    ms = int(min(100, 35 + 0.8 * abs(err)))
    return "RECENTRE", ("MOVE", PIVOT_PWM * d, -PIVOT_PWM * d, ms), f"NUDGE error={err:+.0f} {'right' if d > 0 else 'left'}", ms / 1000.0 + SETTLE_S


# ---------------- main ----------------
def main():
    """Run vision tracking, Arduino serial control loop, and live HTTP HUD."""
    ap = argparse.ArgumentParser(description="4WD Green Line Follower Robot controller")
    ap.add_argument("--camera", default="0", help="Camera index or V4L2 device path (default: 0)")
    ap.add_argument("--port", default="auto", help="Arduino serial port or 'auto'")
    ap.add_argument("--host", default="0.0.0.0", help="HTTP HUD bind host (default: 0.0.0.0)")
    ap.add_argument("--web", type=int, default=WEB_PORT, help="MJPEG live-view HTTP port (default: 8080)")
    ap.add_argument("--dry-run", action="store_true", help="Run vision + live view without an Arduino connected")
    a = ap.parse_args()
    src = int(a.camera) if a.camera.isdigit() else a.camera

    uno = DummyUno() if a.dry_run else Uno(a.port)
    try:
        cam = Cam(src)
    except SystemExit:
        uno.close()
        raise
    start_web(a.web, host=a.host)
    print("Running. Ctrl+C to stop.", flush=True)
    mode, recentre_start = "GO", 0.0
    green_count, last_stamp = 0, 0.0
    t_poll = t_print = 0.0
    status = "starting"
    last_tag = ""

    try:
        while True:
            now = time.time()
            frame, stamp = cam.read()
            if now - t_poll > 0.15:
                uno.poll()
                t_poll = now
            if frame is not None:
                STATE["frame"] = frame
            STATE["dist"] = uno.dist

            if frame is None or now - stamp > FRAME_TIMEOUT_S:
                uno.stop()
                green_count = 0
                mode = "GO"
                status = "NO FRAME from camera - STOPPED"
            elif uno.dist < STOP_CM:
                uno.stop()
                green_count = 0
                mode = "GO"
                status = f"OBSTACLE {uno.dist} cm - STOPPED"
            elif stamp == last_stamp:
                time.sleep(0.005)
                continue
            else:
                last_stamp = stamp
                found, err, mask = find_tape(frame)
                STATE["mask"], STATE["err"] = mask, err
                green_count = green_count + 1 if found else 0
                prev_mode = mode
                recentre_elapsed = now - recentre_start
                mode, action, status, extra_sleep = step_fsm(mode, green_count, err, recentre_elapsed)
                if prev_mode == "GO" and mode == "RECENTRE":
                    recentre_start = now
                if action is not None:
                    if action[0] == "STOP":
                        uno.stop()
                    else:
                        uno.move(action[1], action[2], action[3])
                if extra_sleep > 0.0:
                    STATE["status"] = status
                    print(f"{status}  dist={uno.dist}cm", flush=True)
                    time.sleep(extra_sleep)
                    continue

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
