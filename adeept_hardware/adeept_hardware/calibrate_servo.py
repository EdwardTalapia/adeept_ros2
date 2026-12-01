"""Interactive single-servo calibration over ServoSerial (no ROS needed).

  ros2 run adeept_hardware calibrate_servo --port /dev/ttyUSB0 --joint A1 \
      --file /workspace/src/adeept_jog/adeept_hardware/config/servo_calibration.yaml

Only the selected servo is attached; the other joints are limp, so SUPPORT THE ARM.
The first command attaches the servo, which then snaps to that angle.

Commands (type then Enter):
  + / -       step +1 / -1 deg         +5 / -10   step by N deg
  g 100       go to 100 deg (ramped)
  z           mark current angle as zero_deg   (joint matches URDF q = 0)
  l / h       mark current angle as min_deg / max_deg
  s           mark current angle as start_deg  (pose you place the arm in at power-up)
  d 1 / d -1  set direction
  p           print the values so far
  w           write values into the calibration file (backup: .bak) and enable the joint
  q           quit (servo holds its last angle)
"""
import argparse
import shutil
import time

import yaml

from adeept_hardware.calibration import FIRMWARE_LIMITS, load_calibration
from adeept_hardware.servo_link import LinkError, ServoLink

RAMP_DELAY_S = 0.005  # 1 deg per 50 ms = 20 deg/s


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--joint", required=True, help="URDF joint name, e.g. A1")
    ap.add_argument("--file", required=True, help="servo_calibration.yaml to read/update")
    args = ap.parse_args()

    cal = {j.joint_name: j for j in load_calibration(args.file)}
    if args.joint not in cal:
        raise SystemExit(f"{args.joint} not in {args.file}; joints: {list(cal)}")
    j = cal[args.joint]
    lo, hi = FIRMWARE_LIMITS[j.servo_id]
    vals = dict(zero_deg=j.zero_deg, direction=j.direction, min_deg=j.min_deg,
                max_deg=j.max_deg, start_deg=j.start_deg)

    print(__doc__.split("Commands")[1])
    print(f"Joint {j.joint_name} = servo {j.servo_id} (pin {j.pin}), firmware range {lo}..{hi}")
    first = input(f"First command angle (servo will SNAP here) [{j.start_deg}]: ").strip()
    angle = int(first) if first else j.start_deg
    if not lo <= angle <= hi:
        raise SystemExit("outside firmware range")

    import serial
    with serial.Serial(args.port, 115200, timeout=0.5, write_timeout=0.5) as port:
        link = ServoLink(port)
        link.handshake()
        link.send(j.servo_id, angle)

        def go(target):
            nonlocal angle
            if not lo <= target <= hi:
                target = max(lo, min(hi, target))
                print(f"  clamped to firmware range {lo}..{hi}: going to {target}")
            while angle != target:
                angle += 1 if target > angle else -1
                link.send(j.servo_id, angle)
                time.sleep(RAMP_DELAY_S)

        while True:
            try:
                cmd = input(f"[{j.joint_name} servo {j.servo_id} @ {angle} deg] > ").strip()
            except EOFError:
                cmd = "q"
            try:
                if cmd in ("+", "-"):
                    go(angle + (1 if cmd == "+" else -1))
                elif cmd[:1] in "+-" and cmd[1:].isdigit():
                    go(angle + int(cmd))
                elif cmd.startswith("g "):
                    go(int(cmd[2:]))
                elif cmd in ("z", "l", "h", "s"):
                    key = {"z": "zero_deg", "l": "min_deg", "h": "max_deg", "s": "start_deg"}[cmd]
                    vals[key] = angle
                    print(f"  {key} = {angle}")
                elif cmd in ("d 1", "d +1", "d -1"):
                    vals["direction"] = -1 if cmd.endswith("-1") else 1
                    print(f"  direction = {vals['direction']}")
                elif cmd == "p":
                    print("  " + ", ".join(f"{k}={v}" for k, v in vals.items()))
                elif cmd == "w":
                    write(args.file, j.joint_name, vals)
                elif cmd == "q":
                    print("Servo holds its last angle.")
                    return
                elif cmd:
                    print("  unknown command")
            except LinkError as e:
                raise SystemExit(f"Serial fault: {e}")
            except ValueError as e:
                print(f"  {e}")


def write(path, joint_name, vals):
    # l/h are just "the two ends"; store the smaller servo number as min_deg.
    if vals["min_deg"] > vals["max_deg"]:
        vals["min_deg"], vals["max_deg"] = vals["max_deg"], vals["min_deg"]
        print(f"  swapped limits: min_deg={vals['min_deg']}, max_deg={vals['max_deg']}")
    if not vals["min_deg"] <= vals["start_deg"] <= vals["max_deg"]:
        raise ValueError(f"start_deg={vals['start_deg']} is outside the limits "
                         f"{vals['min_deg']}..{vals['max_deg']}; move inside them and "
                         f"press s again. Not written.")
    if not vals["min_deg"] <= vals["zero_deg"] <= vals["max_deg"]:
        print(f"  note: zero_deg={vals['zero_deg']} is outside the limits "
              f"(allowed, but check it)")
    with open(path) as f:
        data = yaml.safe_load(f)
    for entry in data["joints"]:
        if entry["joint_name"] == joint_name:
            entry.update({k: (int(v) if k != "zero_deg" else float(v)) for k, v in vals.items()})
            entry["enabled"] = True
    shutil.copy(path, path + ".bak")
    with open(path, "w") as f:
        yaml.safe_dump(data, f, sort_keys=False)
    load_calibration(path)  # re-validate
    print(f"  written to {path} (backup {path}.bak); {joint_name} enabled")


if __name__ == "__main__":
    main()
