"""Regression and edge-case tests for safety, security and configuration handling."""
from __future__ import annotations

import http.client
import json
import pathlib
import sys
import threading
import types
from collections.abc import Iterator
from unittest import mock

import numpy as np
import pytest

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "pi"))

import robot.hud as hud  # noqa: E402
import robot.main as robot_main  # noqa: E402
import robot.serial_link as serial_link  # noqa: E402
from robot.config import PidConfig, RobotConfig, load_config, validate_serial_port  # noqa: E402
from robot.control import PidController  # noqa: E402
from robot.vision import VisionTracker  # noqa: E402

GREEN = (40, 200, 40)


def tape_frame(cx: int, width: int = 320, height: int = 240) -> np.ndarray:
    frame = np.full((height, width, 3), 235, dtype=np.uint8)
    half = width * 14 // 320
    frame[:, cx - half : cx + half + 1] = GREEN
    return frame


@pytest.mark.parametrize(("width", "height"), [(640, 480), (320, 480), (1280, 720)])
def test_oversized_camera_frames_are_scaled_not_cropped(width: int, height: int) -> None:
    found, err, mask, _ = VisionTracker().detect(tape_frame(width // 2, width, height))
    assert found
    assert abs(err) < 3.0
    assert mask is not None and mask.shape == (240, 320)


@pytest.mark.parametrize(
    "payload",
    [
        {"stop_cmm": 30},
        {"pid": {"kpp": 1}},
        {"stop_cm": 20.9},
        {"stop_cm": True},
        {"stop_cm": "20"},
        {"green_lo": [1, 2]},
        {"green_lo": "abc"},
        {"web_host": 5},
        {"pid": []},
        {"cmd_ms": 900},
        [],
    ],
)
def test_config_rejects_typos_and_lossy_values(tmp_path: pathlib.Path, payload: object) -> None:
    path = tmp_path / "cfg.json"
    path.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(ValueError):
        load_config(path)


def test_partial_config_keeps_defaults_and_shipped_file_matches(tmp_path: pathlib.Path) -> None:
    path = tmp_path / "cfg.json"
    path.write_text('{"stop_cm": 30, "pid": {"kp": 1}}', encoding="utf-8")
    cfg = load_config(path)
    assert (cfg.stop_cm, cfg.pid, cfg.forward_pwm) == (30, PidConfig(kp=1.0), 150)
    assert load_config() == RobotConfig()


def test_main_reports_bad_config_cleanly(tmp_path: pathlib.Path) -> None:
    with pytest.raises(SystemExit, match="Invalid configuration"):
        robot_main.main(["--config", str(tmp_path / "missing.json"), "--dry-run"])


def test_serial_port_validator_rejects_non_ascii_digits() -> None:
    with pytest.raises(ValueError):
        validate_serial_port("COM\u0663")


class _Cam:
    def __init__(self, frames: list[tuple[np.ndarray, float]]) -> None:
        self.frames = frames

    def read(self) -> tuple[np.ndarray, float]:
        return self.frames.pop(0) if len(self.frames) > 1 else self.frames[0]


class _Uno:
    dist, fault_state, connected = 85, "OK", True

    def __init__(self) -> None:
        self.moves: list[tuple[float, float]] = []

    def poll(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def move(self, left: float, right: float, ms: int | None = None) -> None:
        self.moves.append((left, right))


def _drive(frames: list[tuple[np.ndarray, float]], clock: list[float]) -> _Uno:
    cfg = RobotConfig(settle_s=0.0)
    uno = _Uno()
    with mock.patch.object(robot_main.time, "sleep"), mock.patch.object(
        robot_main.time, "monotonic", side_effect=clock
    ):
        robot_main.run_loop(_Cam(frames), uno, VisionTracker(cfg), PidController(0.28, 0.015, 0.08), cfg, len(clock))
    return uno


def test_no_wheel_stalls_when_resuming_after_a_pivot() -> None:
    centre, right = tape_frame(160), tape_frame(235)
    seq = [centre, centre, right, right, centre, centre]
    uno = _drive([(f, 10.0 + i / 100) for i, f in enumerate(seq)], [10.0 + i / 100 for i in range(len(seq))])
    after_pivot = uno.moves[[m[1] < 0 for m in uno.moves].index(True) + 1 :]
    assert after_pivot
    assert all(left > 0 and right_ > 0 for left, right_ in after_pivot)


def test_stale_frame_stops_even_if_wall_clock_steps_backwards() -> None:
    frame = tape_frame(160)
    with mock.patch.object(robot_main.time, "time", return_value=0.0):
        uno = _drive([(frame, 10.0)], [10.0, 11.0])
    assert uno.moves == []
    assert hud.snapshot_state()["status"].startswith("NO FRAME")


def _fake_serial(lines: list[bytes]) -> tuple[types.SimpleNamespace, mock.MagicMock]:
    port = mock.MagicMock()
    port.readline.side_effect = lines
    return types.SimpleNamespace(Serial=mock.MagicMock(return_value=port)), port


def test_handshake_and_reset_skip_queued_telemetry() -> None:
    module, _ = _fake_serial([b"", b"PONG\n", b"D,12,FAULT_OBSTACLE\n", b"OK,RESET\n"])
    with mock.patch.object(serial_link, "serial", module), mock.patch.object(serial_link.time, "sleep"):
        uno = serial_link.Uno("/dev/ttyACM0")
        uno.fault_state = "FAULT_OBSTACLE"
        assert uno.reset_fault()
    assert uno.fault_state == "OK"


def test_blocked_reset_keeps_latch_and_dead_port_disconnects() -> None:
    module, port = _fake_serial([b"PONG\n", b"ERR,RESET_BLOCKED\n"])
    with mock.patch.object(serial_link, "serial", module), mock.patch.object(serial_link.time, "sleep"):
        uno = serial_link.Uno("/dev/ttyACM0")
        uno.fault_state = "FAULT_OBSTACLE"
        assert not uno.reset_fault()
        assert uno.fault_state == "FAULT_OBSTACLE"
        port.write.side_effect = OSError("unplugged")
        assert not uno.reset_fault()
        assert uno.fault_state == "SERIAL_DISCONNECTED"
        assert not uno.reset_fault()


@pytest.fixture
def server() -> Iterator[object]:
    started = []

    def start(token: str | None = None, host: str = "127.0.0.1", cfg: RobotConfig | None = None) -> int:
        srv = hud.start_hud_server(0, host=host, token=token, cfg=cfg or RobotConfig())
        started.append(srv)
        return int(srv.server_address[1])

    yield start
    for srv in started:
        srv.shutdown()
        srv.server_close()
    hud.HudHandler.auth_token = None
    hud.HudHandler.cfg = hud._CFG


def _status(port: int, path: str, headers: dict[str, str], host: str = "127.0.0.1") -> int:
    conn = http.client.HTTPConnection(host, port, timeout=3)
    try:
        conn.request("GET", path, headers=headers)
        return conn.getresponse().status
    finally:
        conn.close()


def test_tokenless_hud_blocks_dns_rebinding(server) -> None:  # type: ignore[no-untyped-def]
    port = server()
    assert _status(port, "/status.json", {}) == 200
    assert _status(port, "/status.json", {"Host": f"localhost:{port}"}) == 200
    assert _status(port, "/status.json", {"Host": "attacker.example"}) == 401
    assert _status(port, "/status.json", {"Host": "[broken"}) == 401


@pytest.mark.parametrize(
    "headers",
    [{"Authorization": "Bearer caf\xe9"}, {"X-HUD-Token": "\xff"}, {"Cookie": "hud_auth=wrong"}],
)
def test_hostile_credentials_get_401_not_a_crash(server, headers: dict[str, str]) -> None:  # type: ignore[no-untyped-def]
    port = server(token="s3cret")  # noqa: S106
    assert _status(port, "/status.json", headers) == 401
    assert _status(port, "/status.json?token=%C3%A9", {}) == 401
    assert _status(port, "/status.json", {"X-HUD-Token": "s3cret"}) == 200


def test_ipv6_loopback_bind(server) -> None:  # type: ignore[no-untyped-def]
    try:
        port = server(host="::1")
    except OSError:
        pytest.skip("IPv6 loopback unavailable")
    assert _status(port, "/status.json", {}, host="::1") == 200


def test_hud_renders_with_the_active_config(server) -> None:  # type: ignore[no-untyped-def]
    cfg = RobotConfig(width=160, height=240)
    port = server(cfg=cfg)
    hud.update_state(frame=tape_frame(160), mask=None)
    with mock.patch.object(hud, "render_hud_jpeg", wraps=hud.render_hud_jpeg) as render:
        conn = http.client.HTTPConnection("127.0.0.1", port, timeout=3)
        conn.request("GET", "/stream")
        conn.getresponse().read(64)
        conn.close()
    assert render.call_args.kwargs["cfg"] is cfg


def test_camera_close_does_not_release_while_thread_is_stuck() -> None:
    gate = threading.Event()
    cap = mock.MagicMock()
    cap.read.side_effect = lambda: (gate.wait(10), (False, None))[1]
    with mock.patch.object(robot_main.cv2, "VideoCapture", return_value=cap):
        cam = robot_main.Cam("x.avi")
    with mock.patch.object(cam._thread, "join"):
        cam.close()
    cap.release.assert_not_called()
    gate.set()
    cam.close()
    cap.release.assert_called_once()
