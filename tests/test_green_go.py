"""Automated unit, property-fuzzing, config, security, and HUD server tests."""
from __future__ import annotations

import json
import pathlib
import sys
import tempfile
import threading
import time
import types
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from unittest import mock

import cv2
import numpy as np
from hypothesis import given, settings
from hypothesis import strategies as st

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "pi"))

import green_go  # noqa: E402
import robot.serial_link as serial_link  # noqa: E402
from robot.config import RobotConfig, load_config, validate_camera_source, validate_serial_port  # noqa: E402
from robot.control import PidController  # noqa: E402
from robot.hud import STATE, start_hud_server  # noqa: E402
from robot.main import run_loop  # noqa: E402
from robot.vision import VisionTracker  # noqa: E402


def make_tape_frame(tape_cx: int | None = None, bg: int = 235) -> np.ndarray:
    """Build a synthetic 320x240 BGR frame with optional vertical green tape."""
    frame = np.full((green_go.H, green_go.W, 3), bg, dtype=np.uint8)
    if tape_cx is not None:
        x0 = max(0, int(tape_cx - 14))
        x1 = min(green_go.W, int(tape_cx + 15))
        frame[:, x0:x1] = (40, 200, 40)
    return frame


class VisionAndControlTests(unittest.TestCase):
    def test_config_validation_and_cli_validators(self) -> None:
        cfg = load_config()
        self.assertEqual(cfg.web_host, "127.0.0.1")
        self.assertEqual(cfg.max_pwm, 175)
        with self.assertRaises(ValueError):
            RobotConfig(width=10)
        with self.assertRaises(ValueError):
            RobotConfig(cmd_ms=999)
        with self.assertRaises(ValueError):
            RobotConfig(far_top=200, far_bot=100)
        with self.assertRaises(ValueError):
            RobotConfig(min_pwm=200, max_pwm=150)
        with self.assertRaises(ValueError):
            RobotConfig(web_port=70000)

        self.assertEqual(validate_camera_source("0"), 0)
        self.assertEqual(validate_camera_source("/dev/video0"), "/dev/video0")
        self.assertEqual(validate_camera_source("http://127.0.0.1:8080/mjpg"), "http://127.0.0.1:8080/mjpg")
        for bad_cam in (
            "",
            "99",
            "../evil.avi",
            "http://evil.example/cam",
            "http://127.0.0.1.evil.com/cam",
            "http://localhost.attacker.com/cam",
            "http://localhost@evil.com/cam",
            "http://127.0.0.1:8080/?q=1",
            "/dev/video0;id",
            "/dev/video0\nid",
            "\\\\server\\share\\vid.mp4",
        ):
            with self.assertRaises(ValueError):
                validate_camera_source(bad_cam)

        for bad_tok in (None, "", "   "):
            with self.assertRaises(ValueError):
                start_hud_server(8080, host="0.0.0.0", token=bad_tok)  # noqa: S104

        self.assertEqual(validate_serial_port("auto"), "auto")
        self.assertEqual(validate_serial_port("/dev/ttyACM0"), "/dev/ttyACM0")
        for bad_port in ("", "/etc/passwd", "COM1;rm -rf"):
            with self.assertRaises(ValueError):
                validate_serial_port(bad_port)

    def test_clamp_and_ramp_pwm(self) -> None:
        self.assertEqual(green_go.clamp_pwm(0), 0)
        self.assertEqual(green_go.clamp_pwm(float("nan")), 0)
        self.assertEqual(green_go.clamp_pwm(float("inf")), 0)
        self.assertEqual(green_go.clamp_pwm(45), green_go.MIN_PWM)
        self.assertEqual(green_go.clamp_pwm(-45), -green_go.MIN_PWM)
        self.assertEqual(green_go.clamp_pwm(160), 160)
        self.assertEqual(green_go.clamp_pwm(999), green_go.MAX_PWM)
        self.assertEqual(green_go.clamp_pwm(-999), -green_go.MAX_PWM)

        self.assertEqual(green_go.ramp_pwm(150, -150), 0)
        self.assertEqual(green_go.ramp_pwm(150, float("nan")), 0)
        self.assertEqual(green_go.ramp_pwm(0, 170), green_go.MIN_PWM)
        self.assertEqual(green_go.ramp_pwm(130, 175, max_step=25), 155)
        self.assertEqual(green_go.ramp_pwm(150, 0), 0)

    def test_pid_controller_and_anti_windup(self) -> None:
        pid = green_go.PidController(kp=0.3, ki=0.1, kd=0.1, integral_limit=10.0)
        out1 = pid.update(20.0, dt=0.1)
        self.assertAlmostEqual(out1, 0.3 * 20.0 + 0.1 * 2.0, places=3)
        for _ in range(50):
            pid.update(50.0, dt=0.1)
        self.assertLessEqual(pid.integral, 10.0)
        self.assertEqual(pid.update(float("nan"), dt=0.1), 0.0)
        self.assertEqual(pid.integral, 0.0)
        pid.reset()
        self.assertEqual(pid.integral, 0.0)
        self.assertIsNone(pid.prev_err)

    def test_find_tape_blank_aligned_shifted_and_lighting(self) -> None:
        found_blank, err_blank, _ = green_go.find_tape(make_tape_frame(None))
        self.assertFalse(found_blank)
        self.assertEqual(err_blank, 0.0)

        for bg in (120, 235):
            found_c, err_c, _, conf = green_go.find_tape_detailed(make_tape_frame(green_go.W // 2, bg=bg))
            self.assertTrue(found_c)
            self.assertLess(abs(err_c), 2.0)
            self.assertGreater(conf, 0.8)

        found_right, err_right, _ = green_go.find_tape(make_tape_frame(green_go.W // 2 + 75))
        self.assertTrue(found_right)
        self.assertGreater(err_right, 65.0)

        found_left, err_left, _ = green_go.find_tape(make_tape_frame(green_go.W // 2 - 75))
        self.assertTrue(found_left)
        self.assertLess(err_left, -65.0)

    def test_find_tape_ignores_stray_reflection(self) -> None:
        frame = make_tape_frame(green_go.W // 2)
        frame[green_go.NEAR_TOP + 10 : green_go.NEAR_TOP + 22, 298:312] = (40, 200, 40)
        found, err, _ = green_go.find_tape(frame)
        self.assertTrue(found)
        self.assertLess(abs(err), 3.0)

        tracker = VisionTracker()
        found_nomask, err_nomask, mask_none, conf_nomask = tracker.detect(frame, copy_full_mask=False)
        self.assertTrue(found_nomask)
        self.assertIsNone(mask_none)
        self.assertLess(abs(err_nomask), 3.0)
        self.assertGreater(conf_nomask, 0.7)

    def test_find_tape_partial_band_and_dummy_uno(self) -> None:
        frame = make_tape_frame(None)
        cx = green_go.W // 2 + 40
        frame[green_go.NEAR_TOP : green_go.NEAR_BOT, cx - 14 : cx + 15] = (40, 200, 40)
        found, err, _, conf = green_go.find_tape_detailed(frame)
        self.assertTrue(found)
        self.assertAlmostEqual(err, 40.0, delta=1.5)
        self.assertLessEqual(conf, 0.7)

        dummy = green_go.DummyUno()
        self.assertEqual(dummy.dist, 200)
        self.assertEqual(dummy.fault_state, "OK")
        dummy.move(150, 150, 200)
        dummy.poll()
        dummy.estop()
        self.assertEqual(dummy.fault_state, "FAULT_ESTOP")
        self.assertTrue(dummy.reset_fault())
        dummy.close()

    def test_find_tape_none_or_empty_and_step_fsm_transitions(self) -> None:
        found_none, err_none, mask_none = green_go.find_tape(None)
        self.assertFalse(found_none)
        self.assertEqual(err_none, 0.0)
        self.assertIsNone(mask_none)

        mode, act, status, _ = green_go.step_fsm("GO", 1, 0.0, 0.0)
        self.assertEqual((mode, act, status), ("GO", ("STOP",), "NO GREEN - STOPPED"))

        mode, act, status, slp = green_go.step_fsm("GO", 2, 10.0, 0.0)
        self.assertEqual(mode, "GO")
        self.assertIsNotNone(act)
        assert act is not None
        self.assertEqual(act[0], "MOVE")
        self.assertIn("ON TAPE - FORWARD", status)
        self.assertEqual(slp, 0.0)

        mode, act, status, _ = green_go.step_fsm("GO", 3, 45.0, 0.0)
        self.assertEqual((mode, act), ("RECENTRE", ("STOP",)))
        self.assertIn("OFF CENTRE", status)

        mode, act, status, slp = green_go.step_fsm("RECENTRE", 3, 45.0, 1.0)
        self.assertEqual(mode, "RECENTRE")
        self.assertEqual(act, ("MOVE", green_go.PIVOT_PWM, -green_go.PIVOT_PWM, 71))
        self.assertIn("NUDGE", status)
        self.assertGreater(slp, 0.35)

        mode, act, status, _ = green_go.step_fsm("RECENTRE", 3, 10.0, 1.5)
        self.assertEqual((mode, act), ("GO", None))
        self.assertIn("CENTRED", status)

        mode, act, status, _ = green_go.step_fsm("RECENTRE", 3, 45.0, 13.0)
        self.assertEqual((mode, act, status), ("RECENTRE", ("STOP",), "CANNOT RECENTRE - STOPPED"))

    def test_render_mjpeg_status_auth_ratelimit_and_404(self) -> None:
        frame = make_tape_frame(green_go.W // 2)
        found, err, mask, conf = green_go.find_tape_detailed(frame)
        self.assertTrue(found)

        green_go.STATE.update(
            {
                "frame": frame,
                "mask": mask,
                "err": err,
                "confidence": conf,
                "status": "ON TAPE - FORWARD error=+0",
                "dist": 85,
                "fault": "OK",
                "pwm_l": 150,
                "pwm_r": 150,
                "connected": True,
            }
        )
        jpg = green_go.render()
        self.assertIsNotNone(jpg)
        assert jpg is not None
        self.assertTrue(jpg.startswith(b"\xff\xd8"))

        test_tok = "secret123"  # noqa: S105
        green_go.Handler.auth_token = test_tok
        green_go.Handler._ip_conns.clear()
        ThreadingHTTPServer.daemon_threads = True
        srv = ThreadingHTTPServer(("127.0.0.1", 0), green_go.Handler)
        port = srv.server_address[1]
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            with self.assertRaises(urllib.error.HTTPError) as unauth:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/status.json", timeout=3)  # noqa: S310
            self.assertEqual(unauth.exception.code, 401)

            req = urllib.request.Request(
                f"http://127.0.0.1:{port}/status.json",
                headers={"Authorization": f"Bearer {test_tok}"},
            )
            with urllib.request.urlopen(req, timeout=3) as resp:  # noqa: S310
                self.assertEqual(resp.status, 200)
                self.assertEqual(resp.headers.get("X-Content-Type-Options"), "nosniff")
                self.assertEqual(resp.headers.get("X-Frame-Options"), "DENY")
                data = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(data["dist_cm"], 85)
                self.assertEqual(data["fault"], "OK")

            with urllib.request.urlopen(f"http://127.0.0.1:{port}/?token={test_tok}", timeout=3) as resp:  # noqa: S310
                self.assertEqual(resp.status, 200)
                self.assertIn("style-src 'self'", resp.headers.get("Content-Security-Policy", ""))
                set_cookie = resp.headers.get("Set-Cookie", "")
                self.assertIn("hud_auth=", set_cookie)
                self.assertIn("HttpOnly", set_cookie)
                self.assertIn("SameSite=Strict", set_cookie)
                self.assertIn("/stream", resp.read().decode("utf-8"))

                cookie_pair = set_cookie.split(";", 1)[0]
                css_req = urllib.request.Request(
                    f"http://127.0.0.1:{port}/hud.css",
                    headers={"Cookie": cookie_pair},
                )
                with urllib.request.urlopen(css_req, timeout=3) as css_resp:  # noqa: S310
                    self.assertEqual(css_resp.status, 200)
                    self.assertIn("max-width:960px", css_resp.read().decode("utf-8"))

            with urllib.request.urlopen(f"http://127.0.0.1:{port}/hud.css?token={test_tok}", timeout=3) as resp:  # noqa: S310
                self.assertEqual(resp.status, 200)
                self.assertIn("max-width:960px", resp.read().decode("utf-8"))

            with urllib.request.urlopen(f"http://127.0.0.1:{port}/stream?token={test_tok}", timeout=3) as resp:  # noqa: S310
                chunk = resp.read(4096)
                self.assertIn(b"Content-Type: image/jpeg", chunk)
                self.assertIn(b"\xff\xd8", chunk)

            with self.assertRaises(urllib.error.HTTPError) as ctx:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/unknown?token={test_tok}", timeout=3)  # noqa: S310
            self.assertEqual(ctx.exception.code, 404)

            # Rate-limit check when IP connection table is above cap (deterministic across thread exit)
            green_go.Handler._ip_conns["127.0.0.1"] = 99
            with self.assertRaises(urllib.error.HTTPError) as rl:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/status.json?token={test_tok}", timeout=3)  # noqa: S310
            self.assertEqual(rl.exception.code, 429)
        finally:
            green_go.Handler._ip_conns.clear()
            green_go.Handler._total_conns = 0
            green_go.Handler.auth_token = None
            srv.shutdown()
            srv.server_close()

    def test_uno_serial_protocol_faults_and_disconnect(self) -> None:
        fake_ser = mock.MagicMock()
        fake_ser.readline.side_effect = [b"PONG\n", b"OK,RESET\n"]
        fake_ser.in_waiting = 32
        fake_ser.read.return_value = b"D,14,FAULT_OBSTACLE\r\n"
        fake_serial_mod = types.SimpleNamespace(Serial=mock.MagicMock(return_value=fake_ser))

        with mock.patch.object(serial_link, "serial", fake_serial_mod), \
             mock.patch.object(serial_link.time, "sleep", return_value=None):
            uno = green_go.Uno(port="/dev/ttyACM0")
            self.assertEqual(uno.dist, -1)
            fake_ser.write.assert_any_call(b"P\n")
            uno.move(40, 260, 150)
            fake_ser.write.assert_any_call(b"M,130,175,150\n")
            uno.poll()
            self.assertEqual(uno.dist, 14)
            self.assertEqual(uno.fault_state, "FAULT_OBSTACLE")
            self.assertTrue(uno.reset_fault())
            self.assertEqual(uno.fault_state, "OK")
            uno.estop()
            self.assertEqual(uno.fault_state, "FAULT_ESTOP")

            fake_ser.write.side_effect = OSError("USB disconnected")
            uno.poll()
            self.assertFalse(uno.connected)
            self.assertEqual(uno.fault_state, "SERIAL_DISCONNECTED")
            self.assertEqual(uno.dist, -1)
            uno.close()
            fake_ser.close.assert_called_once()

        bad_ser = mock.MagicMock()
        bad_ser.readline.return_value = b"GARBAGE\n"
        bad_serial_mod = types.SimpleNamespace(Serial=mock.MagicMock(return_value=bad_ser))
        with mock.patch.object(serial_link, "serial", bad_serial_mod), \
             mock.patch.object(serial_link.time, "sleep", return_value=None):
            with self.assertRaises(SystemExit):
                green_go.Uno(port="/dev/ttyACM0")
            bad_ser.close.assert_called_once()

    def test_parse_args_and_cam_reads_video_file(self) -> None:
        args = green_go.parse_args(["--dry-run", "--web", "9090", "--hud-token", "abc"])
        self.assertTrue(args.dry_run)
        self.assertEqual(args.web, 9090)
        self.assertEqual(args.token, "abc")

        with tempfile.TemporaryDirectory() as tmpdir:
            vid_path = pathlib.Path(tmpdir) / "test.avi"
            fourcc = cv2.VideoWriter_fourcc(*"MJPG")  # type: ignore[attr-defined]
            writer = cv2.VideoWriter(str(vid_path), fourcc, 15.0, (green_go.W, green_go.H))
            self.assertTrue(writer.isOpened())
            for _ in range(10):
                writer.write(make_tape_frame(green_go.W // 2))
            writer.release()

            cam = green_go.Cam(str(vid_path))
            try:
                frame = None
                for _ in range(40):
                    frame, _ = cam.read()
                    if frame is not None:
                        break
                    time.sleep(0.02)
                self.assertIsNotNone(frame)
                found, err, _ = green_go.find_tape(frame)
                self.assertTrue(found)
                self.assertLess(abs(err), 2.0)
            finally:
                cam.close()

    def test_controller_run_loop_branches(self) -> None:
        cfg = RobotConfig(settle_s=0.0, line_loss_grace_frames=1)
        pid = PidController(cfg.pid.kp, cfg.pid.ki, cfg.pid.kd, cfg.pid.integral_limit)
        tracker = VisionTracker(cfg)

        f_center = make_tape_frame(cfg.width // 2)
        f_right = make_tape_frame(cfg.width // 2 + 75)
        f_blank = make_tape_frame(None)

        class FakeCam:
            def __init__(self) -> None:
                self.idx = 0
                self.seq: list[tuple[np.ndarray | None, float]] = [
                    (None, 0.0),                        # NO FRAME
                    (f_center, 100.0),                  # green_count=1 -> NO GREEN
                    (f_center, 100.03),                 # green_count=2 -> ON TAPE FORWARD
                    (f_blank, 100.06),                  # miss_streak=1 -> LINE GAP HOLD
                    (f_center, 100.09),                 # green_count=3 -> ON TAPE FORWARD
                    (f_right, 100.12),                  # OFF CENTRE -> RECENTRE
                    (f_right, 100.15),                  # NUDGE
                    (f_center, 100.18),                 # CENTRED - RESUMING
                    (f_center, 100.21),                 # OBSTACLE (dist=10)
                    (f_center, 100.24),                 # SENSOR FAULT (dist=-1)
                    (f_center, 100.27),                 # ARDUINO FAULT_OBSTACLE
                    (f_center, 100.30),                 # SERIAL DISCONNECTED
                ]

            def read(self) -> tuple[np.ndarray | None, float]:
                if self.idx >= len(self.seq):
                    return self.seq[-1]
                item = self.seq[self.idx]
                self.idx += 1
                return item

        class FakeUno:
            def __init__(self) -> None:
                self.dist = 85
                self.fault_state = "OK"
                self.connected = True
                self.stops = 0
                self.moves: list[tuple[float, float, int | None]] = []
                self.polls = 0

            def poll(self) -> None:
                self.polls += 1

            def stop(self) -> None:
                self.stops += 1

            def move(self, left: float, right: float, ms: int | None = None) -> None:
                self.moves.append((left, right, ms))

        cam = FakeCam()
        uno = FakeUno()

        with mock.patch("robot.main.time.sleep", return_value=None), \
             mock.patch("robot.main.time.time", side_effect=[100.0 + i * 0.03 for i in range(40)]):
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=8)
            self.assertGreaterEqual(len(uno.moves), 2)
            self.assertGreaterEqual(uno.stops, 2)

            uno.dist = 10
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=1)
            self.assertIn("OBSTACLE", STATE["status"])

            uno.dist = -1
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=1)
            self.assertIn("SENSOR FAULT", STATE["status"])

            uno.dist = 85
            uno.fault_state = "FAULT_OBSTACLE"
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=1)
            self.assertIn("FAULT_OBSTACLE", STATE["status"])

            uno.connected = False
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=1)
            self.assertIn("SERIAL DISCONNECTED", STATE["status"])

        # Exercise main() wiring and KeyboardInterrupt clean shutdown
        with mock.patch("robot.main.Cam", return_value=cam), \
             mock.patch("robot.main.run_loop", side_effect=KeyboardInterrupt), \
             mock.patch("robot.main.start_hud_server") as mock_srv:
            cam.close = mock.MagicMock()  # type: ignore[attr-defined]
            green_go.main(["--dry-run", "--web", "18123"])
            mock_srv.assert_called_once()
            cam.close.assert_called_once()


class PropertyFuzzTests(unittest.TestCase):
    @given(st.text(max_size=120))
    @settings(max_examples=80)
    def test_fuzz_parse_uno_line_never_crashes(self, text: str) -> None:
        dist_val, state_val = green_go.parse_uno_line(text)
        if dist_val is not None:
            self.assertGreaterEqual(dist_val, -1)
            self.assertLessEqual(dist_val, 400)
        if state_val is not None:
            self.assertTrue(2 <= len(state_val) <= 24)

    @given(st.integers(-1000, 1000), st.integers(-1000, 1000))
    @settings(max_examples=80)
    def test_fuzz_clamp_and_ramp_invariants(self, prev: int, target: int) -> None:
        c = green_go.clamp_pwm(target)
        self.assertLessEqual(abs(c), green_go.MAX_PWM)
        if c != 0:
            self.assertGreaterEqual(abs(c), green_go.MIN_PWM)
        r = green_go.ramp_pwm(prev, target)
        self.assertLessEqual(abs(r), green_go.MAX_PWM)
        if prev != 0 and target != 0 and (prev > 0) != (target > 0):
            self.assertEqual(r, 0)


if __name__ == "__main__":
    unittest.main()
