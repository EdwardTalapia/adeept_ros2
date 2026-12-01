import math
import os

import pytest

from adeept_hardware.calibration import JointCal, load_calibration
from adeept_hardware.servo_link import LinkError, ServoLink

CAL = os.path.join(os.path.dirname(__file__), "..", "config", "servo_calibration.yaml")


def cal(direction=1, zero=90):
    return JointCal("A0", 1, 9, zero, direction, 60, 120, 90, 15.0, True, "positioning")


def test_shipped_calibration_loads():
    joints = load_calibration(CAL)
    assert [j.joint_name for j in joints] == ["A0", "A1", "A2", "A3", "A5"]
    assert [j.pin for j in joints] == [9, 6, 5, 3, 11]


def test_plus_5_deg_is_plus_0_0872665_rad_when_direction_positive():
    assert cal(1).deg_to_rad(95) == pytest.approx(0.0872665, abs=1e-7)
    assert cal(-1).deg_to_rad(95) == pytest.approx(-0.0872665, abs=1e-7)


def test_round_trip_and_nonstandard_zero():
    j = cal(-1, zero=73)
    for deg in (60, 73, 101.5, 120):
        assert j.rad_to_deg(j.deg_to_rad(deg)) == pytest.approx(deg)
    assert j.deg_to_rad(73) == 0


def test_q_limits_ordered_for_negative_direction():
    lo, hi = cal(-1).q_limits()
    assert lo == pytest.approx(-math.radians(30)) and hi == pytest.approx(math.radians(30))


def test_rejects_bad_start(tmp_path):
    p = tmp_path / "c.yaml"
    p.write_text(open(CAL).read().replace("start_deg: 90", "start_deg: 150", 1))
    with pytest.raises(ValueError):
        load_calibration(str(p))


class FakePort:
    def __init__(self, replies):
        self.replies, self.written = list(replies), []

    def write(self, b): self.written.append(b)
    def readline(self): return self.replies.pop(0) if self.replies else b""  # b"" = timeout
    def reset_input_buffer(self): pass
    def close(self): pass


def test_send_accepts_exact_ack():
    port = FakePort([b"OK 1 95\r\n"])
    ServoLink(port).send(1, 95)
    assert port.written == [b"S1,95\n"]


@pytest.mark.parametrize("reply", [b"", b"ERR range\n", b"OK 1 96\n", b"OK 2 95\n"])
def test_send_raises_on_missing_or_wrong_ack(reply):
    with pytest.raises(LinkError):
        ServoLink(FakePort([reply])).send(1, 95)


def test_handshake(monkeypatch):
    monkeypatch.setattr("time.sleep", lambda s: None)
    ServoLink(FakePort([b"READY\n"])).handshake()
    with pytest.raises(LinkError):
        ServoLink(FakePort([])).handshake(timeout_s=0.05)
