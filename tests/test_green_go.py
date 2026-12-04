"""Automated tests for vision tracking, PID/ramping, HUD auth/routes, and serial faults."""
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

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "pi"))

import green_go  # noqa: E402


def make_tape_frame(tape_cx=None, bg=235):
    """Build a synthetic 320x240 BGR frame with optional vertical green tape."""
    frame = np.full((green_go.H, green_go.W, 3), bg, dtype=np.uint8)
    if tape_cx is not None:
        x0 = max(0, int(tape_cx - 14))
        x1 = min(green_go.W, int(tape_cx + 15))
        frame[:, x0:x1] = (40, 200, 40)
    return frame


class VisionAndControlTests(unittest.TestCase):
    def test_clamp_and_ramp_pwm(self):
        self.assertEqual(green_go.clamp_pwm(0), 0)
        self.assertEqual(green_go.clamp_pwm(45), green_go.MIN_PWM)
        self.assertEqual(green_go.clamp_pwm(-45), -green_go.MIN_PWM)
        self.assertEqual(green_go.clamp_pwm(160), 160)
        self.assertEqual(green_go.clamp_pwm(999), green_go.MAX_PWM)
        self.assertEqual(green_go.clamp_pwm(-999), -green_go.MAX_PWM)

        # Slew-rate limit and safe zero-crossing before reversal
        self.assertEqual(green_go.ramp_pwm(150, -150), 0)
        self.assertEqual(green_go.ramp_pwm(0, 170), green_go.MIN_PWM)
        self.assertEqual(green_go.ramp_pwm(130, 175, max_step=25), 155)
        self.assertEqual(green_go.ramp_pwm(150, 0), 0)

    def test_pid_controller_and_anti_windup(self):
        pid = green_go.PidController(kp=0.3, ki=0.1, kd=0.1, integral_limit=10.0)
        out1 = pid.update(20.0, dt=0.1)
        self.assertAlmostEqual(out1, 0.3 * 20.0 + 0.1 * 2.0, places=3)
        for _ in range(50):
            pid.update(50.0, dt=0.1)
        self.assertLessEqual(pid.integral, 10.0)
        pid.reset()
        self.assertEqual(pid.integral, 0.0)
        self.assertIsNone(pid.prev_err)

    def test_find_tape_blank_aligned_shifted_and_lighting(self):
        found_blank, err_blank, _ = green_go.find_tape(make_tape_frame(None))
        self.assertFalse(found_blank)
        self.assertEqual(err_blank, 0.0)

        for bg in (120, 235):  # dim and bright floor backgrounds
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

    def test_find_tape_ignores_stray_reflection(self):
        # Main tape centred at x=160; small spurious green blob on far right x=300..312
        frame = make_tape_frame(green_go.W // 2)
        frame[green_go.NEAR_TOP + 10:green_go.NEAR_TOP + 22, 298:312] = (40, 200, 40)
        found, err, _ = green_go.find_tape(frame)
        self.assertTrue(found)
        self.assertLess(abs(err), 3.0)

    def test_find_tape_partial_band_and_dummy_uno(self):
        frame = make_tape_frame(None)
        cx = green_go.W // 2 + 40
        frame[green_go.NEAR_TOP:green_go.NEAR_BOT, cx - 14:cx + 15] = (40, 200, 40)
        found, err, _, conf = green_go.find_tape_detailed(frame)
        self.assertTrue(found)
        self.assertAlmostEqual(err, 40.0, delta=1.5)
        self.assertLessEqual(conf, 0.7)  # single-band confidence discount

        dummy = green_go.DummyUno()
        self.assertEqual(dummy.dist, 200)
        self.assertEqual(dummy.fault_state, "OK")
        dummy.move(150, 150, 200)
        dummy.poll()
        dummy.estop()
        self.assertEqual(dummy.fault_state, "FAULT_ESTOP")
        self.assertTrue(dummy.reset_fault())
        dummy.close()

    def test_find_tape_none_or_empty_and_step_fsm_transitions(self):
        found_none, err_none, mask_none = green_go.find_tape(None)
        self.assertFalse(found_none)
        self.assertEqual(err_none, 0.0)
        self.assertIsNone(mask_none)

        mode, act, status, _ = green_go.step_fsm("GO", 1, 0.0, 0.0)
        self.assertEqual((mode, act, status), ("GO", ("STOP",), "NO GREEN - STOPPED"))

        mode, act, status, slp = green_go.step_fsm("GO", 2, 10.0, 0.0)
        self.assertEqual(mode, "GO")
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

    def test_render_mjpeg_status_auth_and_404(self):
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
        self.assertTrue(jpg.startswith(b"\xff\xd8"))

        green_go.Handler.auth_token = "secret123"
        ThreadingHTTPServer.daemon_threads = True
        srv = ThreadingHTTPServer(("127.0.0.1", 0), green_go.Handler)
        port = srv.server_address[1]
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            with self.assertRaises(urllib.error.HTTPError) as unauth:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/status.json", timeout=3)
            self.assertEqual(unauth.exception.code, 401)

            req = urllib.request.Request(
                f"http://127.0.0.1:{port}/status.json",
                headers={"Authorization": "Bearer secret123"},
            )
            with urllib.request.urlopen(req, timeout=3) as resp:
                self.assertEqual(resp.status, 200)
                self.assertEqual(resp.headers.get("X-Content-Type-Options"), "nosniff")
                data = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(data["dist_cm"], 85)
                self.assertEqual(data["fault"], "OK")

            with urllib.request.urlopen(f"http://127.0.0.1:{port}/?token=secret123", timeout=3) as resp:
                self.assertEqual(resp.status, 200)
                self.assertIn("/stream", resp.read().decode("utf-8"))

            with urllib.request.urlopen(f"http://127.0.0.1:{port}/stream?token=secret123", timeout=3) as resp:
                chunk = resp.read(4096)
                self.assertIn(b"Content-Type: image/jpeg", chunk)
                self.assertIn(b"\xff\xd8", chunk)

            with self.assertRaises(urllib.error.HTTPError) as ctx:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/unknown?token=secret123", timeout=3)
            self.assertEqual(ctx.exception.code, 404)
        finally:
            green_go.Handler.auth_token = None
            srv.shutdown()
            srv.server_close()

    def test_uno_serial_protocol_faults_and_disconnect(self):
        fake_ser = mock.MagicMock()
        fake_ser.readline.return_value = b"PONG\n"
        fake_ser.in_waiting = 32
        fake_ser.read.return_value = b"D,14,FAULT_OBSTACLE\r\n"

        fake_serial_mod = types.SimpleNamespace(Serial=mock.MagicMock(return_value=fake_ser))

        with mock.patch.object(green_go, "serial", fake_serial_mod), \
             mock.patch.object(green_go.time, "sleep", return_value=None):
            uno = green_go.Uno(port="/dev/ttyACM0")
            fake_ser.write.assert_any_call(b"P\n")
            uno.move(40, 260, 150)
            fake_ser.write.assert_any_call(b"M,130,175,150\n")
            uno.poll()
            self.assertEqual(uno.dist, 14)
            self.assertEqual(uno.fault_state, "FAULT_OBSTACLE")

            # Disconnect fault sets connected=False cleanly instead of raising
            fake_ser.write.side_effect = OSError("USB disconnected")
            uno.poll()
            self.assertFalse(uno.connected)
            self.assertEqual(uno.fault_state, "SERIAL_DISCONNECTED")
            uno.close()
            fake_ser.close.assert_called_once()

    def test_cam_reads_video_file(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            vid_path = pathlib.Path(tmpdir) / "test.avi"
            fourcc = cv2.VideoWriter_fourcc(*"MJPG")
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


if __name__ == "__main__":
    unittest.main()
