"""Automated tests for vision tracking, PWM clamping, live HUD rendering, and control flow."""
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


def make_tape_frame(tape_cx=None):
    """Build a synthetic 320x240 BGR frame with optional vertical green tape."""
    frame = np.full((green_go.H, green_go.W, 3), 235, dtype=np.uint8)
    if tape_cx is not None:
        x0 = max(0, int(tape_cx - 14))
        x1 = min(green_go.W, int(tape_cx + 14))
        frame[:, x0:x1] = (40, 200, 40)
    return frame


class VisionAndControlTests(unittest.TestCase):
    def test_clamp_pwm_deadzone_and_limits(self):
        self.assertEqual(green_go.clamp_pwm(0), 0)
        self.assertEqual(green_go.clamp_pwm(45), green_go.MIN_PWM)
        self.assertEqual(green_go.clamp_pwm(-45), -green_go.MIN_PWM)
        self.assertEqual(green_go.clamp_pwm(180), 180)
        self.assertEqual(green_go.clamp_pwm(999), 255)
        self.assertEqual(green_go.clamp_pwm(-999), -255)

    def test_find_tape_blank_and_aligned_and_shifted(self):
        found_blank, err_blank, _ = green_go.find_tape(make_tape_frame(None))
        self.assertFalse(found_blank)
        self.assertEqual(err_blank, 0.0)

        found_center, err_center, _ = green_go.find_tape(make_tape_frame(green_go.W // 2))
        self.assertTrue(found_center)
        self.assertLess(abs(err_center), 2.0)

        found_right, err_right, _ = green_go.find_tape(make_tape_frame(green_go.W // 2 + 75))
        self.assertTrue(found_right)
        self.assertGreater(err_right, 65.0)

        found_left, err_left, _ = green_go.find_tape(make_tape_frame(green_go.W // 2 - 75))
        self.assertTrue(found_left)
        self.assertLess(err_left, -65.0)

    def test_find_tape_partial_band_and_dummy_uno(self):
        # Tape visible only in the near band still computes valid error
        frame = make_tape_frame(None)
        cx = green_go.W // 2 + 40
        frame[green_go.NEAR_TOP:green_go.NEAR_BOT, cx - 14:cx + 15] = (40, 200, 40)
        found, err, _ = green_go.find_tape(frame)
        self.assertTrue(found)
        self.assertAlmostEqual(err, 40.0, delta=1.5)

        dummy = green_go.DummyUno()
        self.assertEqual(dummy.dist, 200)
        dummy.move(150, 150, 200)
        dummy.poll()
        dummy.stop()
        dummy.close()

    def test_render_and_mjpeg_http_server(self):
        frame = make_tape_frame(green_go.W // 2)
        found, err, mask = green_go.find_tape(frame)
        self.assertTrue(found)

        green_go.STATE.update(
            {
                "frame": frame,
                "mask": mask,
                "err": err,
                "status": "ON TAPE - FORWARD error=+0",
                "dist": 85,
            }
        )
        jpg = green_go.render()
        self.assertIsNotNone(jpg)
        self.assertTrue(jpg.startswith(b"\xff\xd8"))

        ThreadingHTTPServer.daemon_threads = True
        srv = ThreadingHTTPServer(("127.0.0.1", 0), green_go.Handler)
        port = srv.server_address[1]
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=3) as resp:
                html = resp.read().decode("utf-8")
                self.assertEqual(resp.status, 200)
                self.assertIn("/stream", html)

            with urllib.request.urlopen(f"http://127.0.0.1:{port}/stream", timeout=3) as resp:
                self.assertEqual(resp.status, 200)
                chunk = resp.read(4096)
                self.assertIn(b"Content-Type: image/jpeg", chunk)
                self.assertIn(b"\xff\xd8", chunk)

            with self.assertRaises(urllib.error.HTTPError) as ctx:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/unknown", timeout=3)
            self.assertEqual(ctx.exception.code, 404)
        finally:
            srv.shutdown()
            srv.server_close()

    def test_uno_serial_protocol_with_mock(self):
        fake_ser = mock.MagicMock()
        fake_ser.readline.return_value = b"PONG\n"
        fake_ser.in_waiting = 16
        fake_ser.read.return_value = b"D,42\r\n"

        fake_serial_mod = types.SimpleNamespace(Serial=mock.MagicMock(return_value=fake_ser))

        with mock.patch.object(green_go, "serial", fake_serial_mod), \
             mock.patch.object(green_go.time, "sleep", return_value=None):
            uno = green_go.Uno(port="/dev/ttyACM0")
            fake_ser.write.assert_any_call(b"P\n")
            uno.move(40, 260, 150)
            fake_ser.write.assert_any_call(b"M,130,255,150\n")
            uno.poll()
            self.assertEqual(uno.dist, 42)
            uno.close()
        fake_ser.write.assert_any_call(b"S\n")
        fake_ser.close.assert_called_once()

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
