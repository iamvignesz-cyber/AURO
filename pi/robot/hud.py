"""Read-only HTTP HUD server with token auth, per-IP limits, and on-demand JPEG encode."""
from __future__ import annotations

import hmac
import json
import logging
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, TypedDict

import cv2
import numpy as np
from numpy.typing import NDArray

from robot.config import RobotConfig

LOG = logging.getLogger("robot.hud")
_CFG = RobotConfig()


class HudState(TypedDict):
    """Shared telemetry dictionary rendered onto the HUD."""

    frame: NDArray[np.uint8] | None
    mask: NDArray[np.uint8] | None
    err: float
    confidence: float
    status: str
    dist: int
    fault: str
    pwm_l: int
    pwm_r: int
    connected: bool


STATE: HudState = {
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

_JPEG_CACHE_LOCK = threading.Lock()
_LAST_JPEG: bytes | None = None
_LAST_JPEG_TS: float = 0.0


def render_hud_jpeg(
    state: HudState = STATE,
    cfg: RobotConfig = _CFG,
    min_interval_s: float = 0.0,
) -> bytes | None:
    """Compose side-by-side camera + green mask HUD image and encode as JPEG bytes."""
    global _LAST_JPEG, _LAST_JPEG_TS
    f = state["frame"]
    if f is None:
        return None
    now = time.monotonic()
    with _JPEG_CACHE_LOCK:
        if min_interval_s > 0.0 and _LAST_JPEG is not None and (now - _LAST_JPEG_TS) < min_interval_s:
            return _LAST_JPEG

    left = cv2.resize(f, (cfg.width, cfg.height))
    cv2.line(left, (cfg.width // 2, 0), (cfg.width // 2, cfg.height), (255, 255, 0), 1)
    for y in (cfg.far_top, cfg.near_top, cfg.near_bot - 1):
        cv2.line(left, (0, y), (cfg.width, y), (0, 200, 255), 1)
    m = state["mask"]
    right = cv2.cvtColor(cv2.resize(m, (cfg.width, cfg.height)), cv2.COLOR_GRAY2BGR) if m is not None else np.zeros_like(left)
    img = np.hstack([left, right])
    cv2.putText(img, state["status"][:58], (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
    cv2.putText(
        img,
        f"err={state['err']:+.0f}px  conf={state['confidence']:.2f}  dist={state['dist']}cm  {state['fault']}",
        (4, cfg.height - 8),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.44,
        (0, 255, 255),
        1,
    )
    ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 60])
    if not ok:
        return None
    data = jpg.tobytes()
    with _JPEG_CACHE_LOCK:
        _LAST_JPEG = data
        _LAST_JPEG_TS = now
    return data


class HudHandler(BaseHTTPRequestHandler):
    """Read-only HTTP server handler for HUD (/), MJPEG stream (/stream), and telemetry (/status.json)."""

    auth_token: str | None = None
    max_conns_per_ip: int = 4
    _conn_lock = threading.Lock()
    _ip_conns: dict[str, int] = {}
    _active_streams: int = 0

    def setup(self) -> None:
        self.request.settimeout(5.0)
        super().setup()

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        return

    def _send_common_headers(self) -> None:
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Cache-Control", "no-store")

    def _is_authorized(self) -> bool:
        if not self.auth_token:
            return True
        hdr = self.headers.get("Authorization", "")
        if hdr.startswith("Bearer ") and hmac.compare_digest(hdr[7:], self.auth_token):
            return True
        q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
        tok = q.get("token", [""])[0]
        return bool(tok) and hmac.compare_digest(tok, self.auth_token)

    def _acquire_ip_slot(self) -> bool:
        ip = self.client_address[0]
        with self._conn_lock:
            cur = self._ip_conns.get(ip, 0)
            if cur >= self.max_conns_per_ip:
                return False
            self._ip_conns[ip] = cur + 1
            return True

    def _release_ip_slot(self) -> None:
        ip = self.client_address[0]
        with self._conn_lock:
            cur = self._ip_conns.get(ip, 0)
            if cur <= 1:
                self._ip_conns.pop(ip, None)
            else:
                self._ip_conns[ip] = cur - 1

    def do_GET(self) -> None:  # noqa: N802
        if not self._acquire_ip_slot():
            self.send_response(429)
            self._send_common_headers()
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.end_headers()
            self.wfile.write(b"Too many concurrent connections")
            return
        try:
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
                with self._conn_lock:
                    type(self)._active_streams += 1
                try:
                    while True:
                        jpg = render_hud_jpeg(min_interval_s=0.1)
                        if jpg:
                            self.wfile.write(
                                b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                + str(len(jpg)).encode("ascii")
                                + b"\r\n\r\n"
                                + jpg
                                + b"\r\n"
                            )
                            self.wfile.flush()
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                    pass
                finally:
                    with self._conn_lock:
                        type(self)._active_streams = max(0, type(self)._active_streams - 1)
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
                    b"<!doctype html><html lang='en'><body style='background:#111;color:#eee;text-align:center;font-family:sans-serif'>"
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
        finally:
            self._release_ip_slot()


def start_hud_server(port: int, host: str = _CFG.web_host, token: str | None = None) -> ThreadingHTTPServer:
    """Start daemon HTTP server for read-only live HUD diagnostics."""
    HudHandler.auth_token = token
    ThreadingHTTPServer.daemon_threads = True
    srv = ThreadingHTTPServer((host, port), HudHandler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    LOG.info("Live HUD server listening at http://%s:%d", host, port)
    return srv
