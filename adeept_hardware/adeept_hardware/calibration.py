"""Servo calibration: load/validate the YAML and map degrees <-> radians.

Pure Python (no ROS) so it can be unit-tested anywhere.
"""
import math
from dataclasses import dataclass

import yaml

# Must match lower[]/upper[] in ServoSerial.ino.
FIRMWARE_LIMITS = {1: (0, 180), 2: (0, 180), 3: (0, 180), 4: (0, 180), 5: (0, 180),
                   6: (0, 180)}
FIRMWARE_PINS = {1: 9, 2: 6, 3: 5, 4: 3, 5: 11, 6: 10}


@dataclass(frozen=True)
class JointCal:
    joint_name: str
    servo_id: int
    pin: int
    zero_deg: float
    direction: int
    min_deg: int
    max_deg: int
    start_deg: int
    max_speed_deg_s: float
    enabled: bool
    role: str

    def deg_to_rad(self, servo_deg):
        return self.direction * (servo_deg - self.zero_deg) * math.pi / 180.0

    def rad_to_deg(self, q_rad):
        return self.zero_deg + self.direction * q_rad * 180.0 / math.pi

    def q_limits(self):
        """(lower, upper) joint limits in radians implied by min/max_deg."""
        a, b = self.deg_to_rad(self.min_deg), self.deg_to_rad(self.max_deg)
        return min(a, b), max(a, b)


def load_calibration(path):
    """Return a list of JointCal ordered by servo_id. Raises ValueError if invalid."""
    with open(path) as f:
        data = yaml.safe_load(f)
    joints = []
    for raw in data["joints"]:
        j = JointCal(
            joint_name=str(raw["joint_name"]),
            servo_id=int(raw["servo_id"]),
            pin=int(raw["pin"]),
            zero_deg=float(raw["zero_deg"]),
            direction=int(raw["direction"]),
            min_deg=int(raw["min_deg"]),
            max_deg=int(raw["max_deg"]),
            start_deg=int(raw["start_deg"]),
            max_speed_deg_s=float(raw["max_speed_deg_s"]),
            enabled=bool(raw.get("enabled", False)),
            role=str(raw.get("role", "positioning")),
        )
        _validate(j)
        joints.append(j)
    names = [j.joint_name for j in joints]
    ids = [j.servo_id for j in joints]
    if len(set(names)) != len(names) or len(set(ids)) != len(ids):
        raise ValueError("duplicate joint_name or servo_id in calibration")
    return sorted(joints, key=lambda j: j.servo_id)


def _validate(j):
    where = f"calibration for {j.joint_name}"
    if j.servo_id not in FIRMWARE_LIMITS:
        raise ValueError(f"{where}: servo_id must be 1..6")
    if j.pin != FIRMWARE_PINS[j.servo_id]:
        raise ValueError(f"{where}: pin {j.pin} != firmware pin {FIRMWARE_PINS[j.servo_id]}")
    if j.direction not in (1, -1):
        raise ValueError(f"{where}: direction must be +1 or -1")
    lo, hi = FIRMWARE_LIMITS[j.servo_id]
    if not lo <= j.min_deg <= j.start_deg <= j.max_deg <= hi:
        raise ValueError(f"{where}: need {lo} <= min_deg <= start_deg <= max_deg <= {hi}")
    if not 0 < j.max_speed_deg_s <= 90:
        raise ValueError(f"{where}: max_speed_deg_s must be in (0, 90]")
    if j.role not in ("positioning", "gripper"):
        raise ValueError(f"{where}: role must be positioning or gripper")
