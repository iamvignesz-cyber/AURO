"""Read-only HTTP HUD server with token auth, per-IP limits, and on-demand JPEG encode."""
from __future__ import annotations

import hashlib
import hmac
import ipaddress
import json
import logging
import socket
import threading
import time
import urllib.parse
from http.cookies import CookieError, SimpleCookie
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

_STATE_LOCK = threading.RLock()
_JPEG_CACHE_LOCK = threading.Lock()
_LAST_JPEG: bytes | None = None
_LAST_JPEG_TS: float = 0.0


def is_loopback_host(host: str) -> bool:
    """Return True only when host resolves literally to a loopback address or localhost."""
    cleaned = host.strip().strip("[]").lower()
    if cleaned == "localhost":
        return True
    try:
        return ipaddress.ip_address(cleaned).is_loopback
    except ValueError:
        return False


def _secure_equals(supplied: str, expected: str) -> bool:
    """Constant-time comparison that also accepts non-ASCII input without raising."""
    return hmac.compare_digest(supplied.encode("utf-8", "replace"), expected.encode("utf-8", "replace"))


def _host_header_is_loopback(value: str) -> bool:
    """Return True when an HTTP Host header names the local machine (blocks DNS rebinding)."""
    try:
        hostname = urllib.parse.urlsplit(f"//{value}").hostname
    except ValueError:
        return False
    return hostname is not None and is_loopback_host(hostname)


def _session_cookie_digest(token: str) -> str:
    """Derive a constant-length HMAC session cookie value without storing raw token."""
    return hmac.new(token.encode("utf-8"), b"meta-monkey-hud-session", hashlib.sha256).hexdigest()


def update_state(**fields: Any) -> None:
    """Thread-safe partial update of shared HUD telemetry STATE."""
    with _STATE_LOCK:
        for key, value in fields.items():
            if key in STATE:
                STATE[key] = value  # type: ignore[literal-required]


def snapshot_state() -> HudState:
    """Return a consistent snapshot of shared HUD telemetry STATE."""
    with _STATE_LOCK:
        return dict(STATE)  # type: ignore[return-value]


def render_hud_jpeg(
    state: HudState = STATE,
    cfg: RobotConfig = _CFG,
    min_interval_s: float = 0.0,
) -> bytes | None:
    """Compose side-by-side camera + green mask HUD image and encode as JPEG bytes."""
    global _LAST_JPEG, _LAST_JPEG_TS
    use_shared_cache = state is STATE and cfg is HudHandler.cfg
    snap = snapshot_state() if state is STATE else state
    f = snap["frame"]
    if f is None:
        return None
    now = time.monotonic()
    if use_shared_cache and min_interval_s > 0.0:
        with _JPEG_CACHE_LOCK:
            if _LAST_JPEG is not None and (now - _LAST_JPEG_TS) < min_interval_s:
                return _LAST_JPEG

    left = cv2.resize(f, (cfg.width, cfg.height))
    cv2.line(left, (cfg.width // 2, 0), (cfg.width // 2, cfg.height), (255, 255, 0), 1)
    for y in (cfg.far_top, cfg.near_top, cfg.near_bot - 1):
        cv2.line(left, (0, y), (cfg.width, y), (0, 200, 255), 1)
    m = snap["mask"]
    right = cv2.cvtColor(cv2.resize(m, (cfg.width, cfg.height)), cv2.COLOR_GRAY2BGR) if m is not None else np.zeros_like(left)
    img = np.hstack([left, right])
    cv2.putText(img, snap["status"][:58], (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
    cv2.putText(
        img,
        f"err={snap['err']:+.0f}px  conf={snap['confidence']:.2f}  dist={snap['dist']}cm  {snap['fault']}",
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
    if use_shared_cache:
        with _JPEG_CACHE_LOCK:
            _LAST_JPEG = data
            _LAST_JPEG_TS = now
    return data


_HUD_PAGE = (
    b"<!doctype html><html lang='en'><head><meta charset='utf-8'>"
    b"<meta name='viewport' content='width=device-width, initial-scale=1'>"
    b"<title>4WD Robot HUD</title><link rel='stylesheet' href='/hud.css'></head><body><main>"
    b"<h1>4WD Green Line Robot - Read-Only Live HUD (camera | green mask)</h1>"
    b"<img src='/stream' alt='Live robot camera and green HSV mask'>"
    b"<p><a href='/status.json'>Text telemetry (JSON)</a></p></main></body></html>"
)


class HudHandler(BaseHTTPRequestHandler):
    """Read-only HTTP server handler for HUD (/), MJPEG stream (/stream), and telemetry (/status.json)."""

    auth_token: str | None = None
    cfg: RobotConfig = _CFG
    max_conns_per_ip: int = 4
    max_total_conns: int = 16
    _conn_lock = threading.Lock()
    _ip_conns: dict[str, int] = {}
    _total_conns: int = 0
    _active_streams: int = 0

    server_version = "RobotHUD"
    sys_version = ""

    def setup(self) -> None:
        self.request.settimeout(5.0)
        super().setup()

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        return

    @classmethod
    def has_active_streams(cls) -> bool:
        """Return True when at least one /stream client is connected."""
        with cls._conn_lock:
            return cls._active_streams > 0

    def _send_common_headers(self) -> None:
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; script-src 'none'; style-src 'self'; img-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'self'; form-action 'none'",
        )
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Pragma", "no-cache")

    def _is_authorized(self) -> tuple[bool, bool]:
        if not self.auth_token:
            # Token-less mode only exists on loopback binds.
            return _host_header_is_loopback(self.headers.get("Host", "")), False
        hdr = self.headers.get("Authorization", "")
        if hdr.startswith("Bearer ") and _secure_equals(hdr[7:], self.auth_token):
            return True, False
        x_tok = self.headers.get("X-HUD-Token", "")
        if x_tok and _secure_equals(x_tok, self.auth_token):
            return True, False
        cookie_hdr = self.headers.get("Cookie", "")
        if cookie_hdr:
            jar: SimpleCookie = SimpleCookie()
            try:
                jar.load(cookie_hdr)
            except CookieError as exc:
                LOG.debug("Ignoring malformed Cookie header: %s", exc)
                jar = SimpleCookie()
            if "hud_auth" in jar:
                expected = _session_cookie_digest(self.auth_token)
                if _secure_equals(jar["hud_auth"].value, expected):
                    return True, False
        q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
        tok = q.get("token", [""])[0]
        if bool(tok) and _secure_equals(tok, self.auth_token):
            return True, True
        return False, False

    def _acquire_ip_slot(self) -> bool:
        ip = self.client_address[0]
        with self._conn_lock:
            cur = self._ip_conns.get(ip, 0)
            if cur >= self.max_conns_per_ip or type(self)._total_conns >= self.max_total_conns:
                return False
            self._ip_conns[ip] = cur + 1
            type(self)._total_conns += 1
            return True

    def _release_ip_slot(self) -> None:
        ip = self.client_address[0]
        with self._conn_lock:
            cur = self._ip_conns.get(ip, 0)
            if cur <= 1:
                self._ip_conns.pop(ip, None)
            else:
                self._ip_conns[ip] = cur - 1
            type(self)._total_conns = max(0, type(self)._total_conns - 1)

    def do_GET(self) -> None:  # noqa: N802
        if not self._acquire_ip_slot():
            self.send_response(429)
            self._send_common_headers()
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.end_headers()
            self.wfile.write(b"Too many concurrent connections")
            return
        try:
            authed, via_query = self._is_authorized()
            if not authed:
                self.send_response(401)
                self._send_common_headers()
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.end_headers()
                self.wfile.write(b"Unauthorized")
                return

            path = urllib.parse.urlparse(self.path).path
            if via_query and self.auth_token and path in ("/", "/index.html"):
                # Swap the URL token for an HttpOnly cookie so it leaves the address bar and history.
                digest = _session_cookie_digest(self.auth_token)
                self.send_response(303)
                self._send_common_headers()
                self.send_header("Set-Cookie", f"hud_auth={digest}; HttpOnly; SameSite=Strict; Path=/")
                self.send_header("Location", "/")
                self.send_header("Content-Length", "0")
                self.end_headers()
                return
            if path == "/stream":
                self.send_response(200)
                self._send_common_headers()
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                with self._conn_lock:
                    type(self)._active_streams += 1
                try:
                    while True:
                        jpg = render_hud_jpeg(cfg=self.cfg, min_interval_s=0.1)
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
                snap = snapshot_state()
                payload = json.dumps(
                    {
                        "status": snap["status"],
                        "err": round(snap["err"], 2),
                        "confidence": snap["confidence"],
                        "dist_cm": snap["dist"],
                        "fault": snap["fault"],
                        "pwm_l": snap["pwm_l"],
                        "pwm_r": snap["pwm_r"],
                        "connected": snap["connected"],
                    }
                ).encode("utf-8")
                self.send_response(200)
                self._send_common_headers()
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.end_headers()
                self.wfile.write(payload)
            elif path == "/hud.css":
                css = (
                    b"body{background:#111;color:#eee;text-align:center;font-family:sans-serif;margin:1rem}"
                    b"h1{font-size:1.2rem}a{color:#6ee7b7}"
                    b"img{width:95%;max-width:960px;border:1px solid #334;border-radius:8px}"
                )
                self.send_response(200)
                self._send_common_headers()
                self.send_header("Content-Type", "text/css; charset=utf-8")
                self.end_headers()
                self.wfile.write(css)
            elif path in ("/", "/index.html"):
                self.send_response(200)
                self._send_common_headers()
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.end_headers()
                self.wfile.write(_HUD_PAGE)
            else:
                self.send_response(404)
                self._send_common_headers()
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.end_headers()
                self.wfile.write(b"Not found")
        finally:
            self._release_ip_slot()


class _IPv6HudServer(ThreadingHTTPServer):
    address_family = socket.AF_INET6


def start_hud_server(
    port: int, host: str = _CFG.web_host, token: str | None = None, cfg: RobotConfig = _CFG
) -> ThreadingHTTPServer:
    """Start daemon HTTP server for read-only live HUD diagnostics (fails closed if exposed without token)."""
    clean_token = token.strip() if token is not None else None
    if not is_loopback_host(host) and not clean_token:
        raise ValueError(
            f"Refusing unauthenticated non-loopback HUD bind on {host!r}; supply --hud-token or HUD_TOKEN."
        )
    HudHandler.auth_token = clean_token or None
    HudHandler.cfg = cfg
    bind_host = host.strip().strip("[]")
    server_cls = _IPv6HudServer if ":" in bind_host else ThreadingHTTPServer
    server_cls.daemon_threads = True
    srv = server_cls((bind_host, port), HudHandler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    LOG.info(
        "Live HUD server listening at http://%s:%d (auth=%s)",
        host,
        port,
        "enabled" if clean_token else "loopback",
    )
    return srv
