"""Closed-loop test: the real Pi serial client talking to the real Arduino firmware (host build)."""
from __future__ import annotations

import collections
import pathlib
import shutil
import subprocess
import sys
import types
from collections.abc import Iterator
from unittest import mock

import pytest

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "pi"))

import robot.serial_link as serial_link  # noqa: E402

CLEAR_US, NEAR_US = 5000, 700  # about 85 cm and 12 cm

pytestmark = pytest.mark.skipif(shutil.which("g++") is None, reason="g++ is required")


class FirmwarePort:
    """Minimal pyserial-compatible port backed by the compiled firmware process."""

    def __init__(self, binary: pathlib.Path) -> None:
        self.proc = subprocess.Popen([str(binary)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)  # noqa: S603
        self.lines: collections.deque[bytes] = collections.deque()

    @property
    def in_waiting(self) -> int:
        return sum(map(len, self.lines))

    def read(self, size: int) -> bytes:
        data = b"".join(self.lines)
        self.lines.clear()
        if data[size:]:
            self.lines.append(data[size:])
        return data[:size]

    def request(self, line: str) -> list[str]:
        assert self.proc.stdin and self.proc.stdout
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()
        out: list[str] = []
        while (reply := self.proc.stdout.readline().strip()) != "<END>":
            out.append(reply)
        return out

    def write(self, payload: bytes) -> None:
        self.lines.extend(f"{r}\n".encode() for r in self.request(payload.decode().rstrip("\n")))

    def readline(self) -> bytes:
        return self.lines.popleft() if self.lines else b""

    def reset_input_buffer(self) -> None:
        self.lines.clear()

    def close(self) -> None:
        self.proc.terminate()
        self.proc.wait(timeout=5)


@pytest.fixture(scope="module")
def binary(tmp_path_factory: pytest.TempPathFactory) -> pathlib.Path:
    out = tmp_path_factory.mktemp("fw") / "firmware_host"
    subprocess.run(  # noqa: S603
        ["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", str(REPO_ROOT / "tests" / "firmware_host.cpp"), "-o", str(out)],  # noqa: S607
        check=True,
    )
    return out


@pytest.fixture
def link(binary: pathlib.Path) -> Iterator[tuple[serial_link.Uno, FirmwarePort]]:
    port = FirmwarePort(binary)
    module = types.SimpleNamespace(Serial=lambda *a, **k: port)
    with mock.patch.object(serial_link, "serial", module), mock.patch.object(serial_link.time, "sleep"):
        uno = serial_link.Uno("/dev/ttyACM0")
    yield uno, port
    uno.close()


def test_drive_obstacle_latch_and_explicit_reset(link: tuple[serial_link.Uno, FirmwarePort]) -> None:
    uno, port = link
    uno.poll()
    assert (uno.dist, uno.fault_state) == (85, "OK")
    uno.move(150, 150, 400)
    assert port.request("!pwm") == ["150,150"]

    port.request(f"!pulse {NEAR_US}")
    assert port.request("!pwm") == ["0,0"]
    uno.poll()
    assert uno.fault_state == "FAULT_OBSTACLE"
    assert not uno.reset_fault()

    port.request(f"!pulse {CLEAR_US}")
    uno.move(150, 150, 200)
    assert port.request("!pwm") == ["0,0"], "latch must survive the obstacle leaving"
    assert uno.reset_fault()
    uno.move(150, 150, 200)
    assert port.request("!pwm") == ["150,150"]


def test_sensor_unplug_and_estop(link: tuple[serial_link.Uno, FirmwarePort]) -> None:
    uno, port = link
    port.request("!pulse 0")
    uno.poll()
    assert (uno.dist, uno.fault_state) == (-1, "FAULT_SENSOR")
    port.request(f"!pulse {CLEAR_US}")
    assert uno.reset_fault()
    uno.estop()
    uno.poll()
    assert uno.fault_state == "FAULT_ESTOP"


def test_embedded_nul_is_rejected(link: tuple[serial_link.Uno, FirmwarePort]) -> None:
    _, port = link
    assert port.request("P\x00M,150,150,200") == ["ERR,UNKNOWN"]
