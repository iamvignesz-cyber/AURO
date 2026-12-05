"""Validated 115200-baud serial link for the Arduino Uno safety slave."""
from __future__ import annotations

import glob
import logging
import re
import sys
import threading
import time
from typing import Any

from robot.config import RobotConfig, validate_serial_port
from robot.control import clamp_pwm

try:
    import serial
except ImportError:  # Allow --dry-run and unit testing without pyserial installed
    serial = None

LOG = logging.getLogger("robot.serial")
__all__ = ["DummyUno", "Uno", "parse_uno_line", "serial"]
_DIST_RE = re.compile(r"^D,(-?\d{1,4})(?:,([A-Z0-9_]{2,24}))?$")
_LATCH_RE = re.compile(r"^ERR,LATCHED,([A-Z0-9_]{2,24})$")
_CFG = RobotConfig()


def parse_uno_line(line: str) -> tuple[int | None, str | None]:
    """Parse validated distance and fault state from a single Arduino serial line."""
    clean = line.strip()
    if not clean or len(clean) > 64:
        return None, None
    m_dist = _DIST_RE.match(clean)
    if m_dist:
        val = int(m_dist.group(1))
        if -1 <= val <= 400:
            state = m_dist.group(2) if m_dist.group(2) else None
            return val, state
        return None, None
    m_latch = _LATCH_RE.match(clean)
    if m_latch:
        return None, m_latch.group(1)
    return None, None


class Uno:
    """115200-baud USB serial client for the Arduino Uno motor & ultrasonic safety slave."""

    def __init__(self, port: str = "auto", cfg: RobotConfig = _CFG) -> None:
        if serial is None:
            sys.exit("pyserial is not installed. Run: pip install -r pi/requirements.txt (or use --dry-run).")
        validated_port = validate_serial_port(port)
        ports = (
            sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
            if validated_port == "auto"
            else [validated_port]
        )
        if not ports:
            sys.exit("Arduino not found. Check the USB cable (or run with --dry-run for vision testing).")
        self.cfg = cfg
        self._lock = threading.Lock()
        self._rx_buf = ""
        self._reply_timeout_s = max(1.0, cfg.frame_timeout_s * 2.0)
        self.ser: Any = serial.Serial(ports[0], 115200, timeout=0.02)
        time.sleep(2.2)
        self.ser.reset_input_buffer()
        self.ser.write(b"P\n")
        reply = self._await_reply(("PONG",))
        if reply != "PONG":
            try:
                self.ser.close()
            except OSError as exc:
                LOG.debug("Ignoring serial close error after failed handshake: %s", exc)
            sys.exit(f"Arduino handshake failed on {ports[0]}: expected 'PONG', got {reply!r}")
        LOG.info("Arduino %s handshake reply: %s", ports[0], reply)
        self.dist = -1
        self.fault_state = "OK"
        self.connected = True
        self._last_rx_ts = time.monotonic()

    def _await_reply(self, prefixes: tuple[str, ...], timeout_s: float = 0.25, max_lines: int = 12) -> str:
        """Read lines until one starts with an expected prefix; return the last line seen.

        Bounded by both time and line count. Telemetry already queued ahead of the
        reply (for example a late ``D,...``) is skipped.
        """
        deadline = time.monotonic() + timeout_s
        last = ""
        for _ in range(max_lines):
            line = self.ser.readline().decode(errors="ignore").strip()
            if line:
                last = line
                if line.startswith(prefixes):
                    break
            if time.monotonic() >= deadline:
                break
        return last

    def _safe_write(self, payload: bytes) -> bool:
        if not self.connected:
            return False
        try:
            with self._lock:
                self.ser.write(payload)
            return True
        except OSError as exc:
            LOG.error("Serial write failed (%s); latching SERIAL_DISCONNECTED", exc)
            self.connected = False
            self.fault_state = "SERIAL_DISCONNECTED"
            self.dist = -1
            return False

    def move(self, left: float, right: float, ms: int | None = None) -> None:
        """Send clamped motor pulse within 1..500 ms Arduino watchdog."""
        dur = self.cfg.cmd_ms if ms is None else ms
        dur = max(1, min(500, int(dur)))
        l_pwm = clamp_pwm(left, min_pwm=self.cfg.min_pwm, max_pwm=self.cfg.max_pwm)
        r_pwm = clamp_pwm(right, min_pwm=self.cfg.min_pwm, max_pwm=self.cfg.max_pwm)
        self._safe_write(f"M,{l_pwm},{r_pwm},{dur}\n".encode("ascii"))

    def stop(self) -> None:
        """Send immediate motor stop command."""
        self._safe_write(b"S\n")

    def estop(self) -> None:
        """Send latched emergency-stop command."""
        self._safe_write(b"E\n")
        self.fault_state = "FAULT_ESTOP"

    def reset_fault(self) -> bool:
        """Request explicit fault reset; succeeds only if Arduino sensor check passes."""
        if not self.connected:
            return False
        try:
            with self._lock:  # hold across write + read so no other command interleaves
                self.ser.write(b"R\n")
                reply = self._await_reply(("OK,RESET", "ERR,RESET_BLOCKED"))
            if reply.startswith("OK,RESET"):
                self.fault_state = "OK"
                self._last_rx_ts = time.monotonic()
                return True
        except OSError:
            self.connected = False
            self.fault_state = "SERIAL_DISCONNECTED"
            self.dist = -1
        return False

    def poll(self) -> None:
        """Query distance and fault state from Arduino and validate response."""
        if not self._safe_write(b"D\n"):
            return
        try:
            with self._lock:
                waiting = int(getattr(self.ser, "in_waiting", 0) or 0)
                chunk = self.ser.read(waiting) if waiting > 0 else self.ser.readline()
            got_valid = False
            if chunk:
                self._rx_buf += chunk.decode(errors="ignore")
                if len(self._rx_buf) > 512:
                    self._rx_buf = self._rx_buf[-256:]
                while "\n" in self._rx_buf:
                    line, self._rx_buf = self._rx_buf.split("\n", 1)
                    dist_val, state_val = parse_uno_line(line)
                    if dist_val is not None:
                        self.dist = dist_val
                        got_valid = True
                    if state_val is not None:
                        self.fault_state = state_val
                        got_valid = True
            now = time.monotonic()
            if got_valid:
                self._last_rx_ts = now
            elif now - self._last_rx_ts > self._reply_timeout_s:
                LOG.error("Arduino telemetry timed out (> %.2fs); latching SERIAL_TIMEOUT", self._reply_timeout_s)
                self.connected = False
                self.fault_state = "SERIAL_TIMEOUT"
                self.dist = -1
        except OSError as exc:
            LOG.error("Serial read failed (%s); latching SERIAL_DISCONNECTED", exc)
            self.connected = False
            self.fault_state = "SERIAL_DISCONNECTED"
            self.dist = -1

    def close(self) -> None:
        """Stop motors cleanly and close serial port."""
        try:
            self.stop()
        except OSError as exc:
            LOG.debug("Ignoring serial stop error on close: %s", exc)
        finally:
            try:
                with self._lock:
                    self.ser.close()
            except OSError as exc:
                LOG.debug("Ignoring serial close error: %s", exc)


class DummyUno:
    """No-op Arduino stub for --dry-run vision & HUD calibration without hardware."""

    def __init__(self) -> None:
        self.dist = 200
        self.fault_state = "OK"
        self.connected = True
        LOG.info("DummyUno active (--dry-run: serial motor output disabled)")

    def move(self, left: float, right: float, ms: int | None = None) -> None:
        pass

    def stop(self) -> None:
        pass

    def estop(self) -> None:
        self.fault_state = "FAULT_ESTOP"

    def reset_fault(self) -> bool:
        self.fault_state = "OK"
        return True

    def poll(self) -> None:
        pass

    def close(self) -> None:
        pass
