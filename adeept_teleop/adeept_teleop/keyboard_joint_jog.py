"""keyboard_joint_jog: focused-window keyboard jogging -> /arm/joint_command.

Keys (window must have focus)
  1-4    select positioning joint (servo order from the calibration file)
  A / D  hold to move the selected joint negative / positive
  O / C  hold to move the gripper + / -   (set the gripper's calibration
         direction so that O opens)
  Space  stop (snap targets to the bridge's accepted positions)
  Q/Esc  quit

Behaviour
  * Targets start from /joint_states, so nothing moves until the bridge reports
    a joint. Only joints present in /joint_states can be moved.
  * Publishes at a fixed rate (publish_hz, default 20 Hz), integrating
    jog speed with measured dt; never per OS key-repeat event.
  * Targets are clamped to the calibrated limits.
  * Focus loss, release, Space, a stalled loop (dt > 0.25 s) or stale
    /joint_states (> 0.5 s) stops target updates. Nothing auto-returns home.
"""
import math
import threading
import time
import tkinter as tk

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from adeept_hardware.calibration import load_calibration

RELEASE_DEBOUNCE_MS = 40   # X11 auto-repeat sends release+press pairs
STATE_STALE_S = 0.5
MAX_DT_S = 0.25
MOTION_KEYS = ("a", "d", "o", "c")


class JogNode(Node):
    def __init__(self):
        super().__init__("keyboard_joint_jog")
        cal_file = self.declare_parameter("calibration_file", "").value
        jog_speed = math.radians(self.declare_parameter("jog_speed_deg_s", 10.0).value)
        grip_speed = math.radians(self.declare_parameter("gripper_speed_deg_s", 15.0).value)
        self.publish_hz = self.declare_parameter("publish_hz", 20.0).value
        if not cal_file:
            raise RuntimeError("parameter calibration_file is required")
        cal = load_calibration(cal_file)
        self.joints = [j for j in cal if j.role == "positioning"][:4]
        self.gripper = next((j for j in cal if j.role == "gripper"), None)
        every = self.joints + ([self.gripper] if self.gripper else [])
        self.limits = {j.joint_name: j.q_limits() for j in every}
        # Never jog faster than the bridge will move the servo.
        self.speed = {j.joint_name: min(grip_speed if j.role == "gripper" else jog_speed,
                                        math.radians(j.max_speed_deg_s))
                      for j in every}

        self.lock = threading.Lock()
        self.state = {}            # joint -> accepted position (rad)
        self.state_time = 0.0
        self.status = "no bridge status yet"
        self.pub = self.create_publisher(JointState, "arm/joint_command", 10)
        self.create_subscription(JointState, "joint_states", self._on_state, 10)
        self.create_subscription(String, "arm/bridge_status", self._on_status, 10)

    def _on_state(self, msg):
        with self.lock:
            for n, q in zip(msg.name, msg.position):
                self.state[n] = q
            self.state_time = time.monotonic()

    def _on_status(self, msg):
        with self.lock:
            self.status = msg.data

    def publish(self, targets):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(targets)
        msg.position = list(targets.values())
        self.pub.publish(msg)


class JogWindow:
    def __init__(self, node):
        self.node = node
        self.targets = {}          # joint -> target (rad); only initialised joints
        self.selected = 0
        self.held = set()          # motion keys currently held
        self.pending_release = {}  # key -> tk after-id
        self.focused = False
        self.last_tick = time.monotonic()

        self.root = tk.Tk()
        self.root.title("ADEEPT keyboard jog")
        self.label = tk.Label(self.root, font=("Monospace", 12), justify="left",
                              anchor="nw", padx=12, pady=12)
        self.label.pack(fill="both", expand=True)
        self.root.geometry("600x380")
        self.root.bind("<KeyPress>", self._on_press)
        self.root.bind("<KeyRelease>", self._on_release)
        self.root.bind("<FocusIn>", lambda e: self._set_focus(True))
        self.root.bind("<FocusOut>", lambda e: self._set_focus(False))
        self.root.protocol("WM_DELETE_WINDOW", self.quit)
        self.root.after(0, self._tick)

    # ------------------------------------------------------------- input
    def _on_press(self, e):
        key = e.keysym.lower()
        if key in self.pending_release:  # auto-repeat: cancel the fake release
            self.root.after_cancel(self.pending_release.pop(key))
        if key in ("1", "2", "3", "4"):
            idx = int(key) - 1
            if idx < len(self.node.joints) and idx != self.selected:
                self._stop()
                self.selected = idx
        elif key in MOTION_KEYS:
            self.held.add(key)
        elif key == "space":
            self._stop()
        elif key in ("q", "escape"):
            self.quit()

    def _on_release(self, e):
        key = e.keysym.lower()
        if key in MOTION_KEYS:
            if key in self.pending_release:
                self.root.after_cancel(self.pending_release[key])
            self.pending_release[key] = self.root.after(
                RELEASE_DEBOUNCE_MS, lambda: self._released(key))

    def _released(self, key):
        self.pending_release.pop(key, None)
        self.held.discard(key)
        self._snap(self._joint_for(key))

    def _set_focus(self, focused):
        self.focused = focused
        if not focused:
            self._stop()

    def _joint_for(self, key):
        if key in ("o", "c"):
            return self.node.gripper.joint_name if self.node.gripper else None
        return self.node.joints[self.selected].joint_name if self.node.joints else None

    def _snap(self, name):
        """Set one target to the bridge's accepted position (stops that joint)."""
        with self.node.lock:
            q = self.node.state.get(name)
        if name in self.targets and q is not None:
            self.targets[name] = q

    def _stop(self):
        self.held.clear()
        for name in list(self.targets):
            self._snap(name)

    # -------------------------------------------------------------- loop
    def _tick(self):
        now = time.monotonic()
        dt, self.last_tick = now - self.last_tick, now
        with self.node.lock:
            state = dict(self.node.state)
            state_age = now - self.node.state_time
            status = self.node.status
        state_ok = state_age < STATE_STALE_S

        # Initialise targets from the bridge's reported state, once per joint.
        for name in self.node.limits:
            if name in state and name not in self.targets:
                self.targets[name] = state[name]

        ok = self.focused and state_ok and dt <= MAX_DT_S
        if self.held and not ok:
            self._stop()
        moving = []
        for minus, plus in (("a", "d"), ("c", "o")):
            direction = (plus in self.held) - (minus in self.held)
            name = self._joint_for(plus)
            if direction and name in self.targets:
                lo, hi = self.node.limits[name]
                q = self.targets[name] + direction * self.node.speed[name] * dt
                self.targets[name] = min(max(q, lo), hi)
                moving.append(name)

        if self.targets and state_ok:
            self.node.publish(dict(self.targets))
        self._draw(state, state_ok, status, moving)
        self.root.after(int(1000 / self.node.publish_hz), self._tick)

    def _line(self, mark, label, name, state):
        if name not in self.targets:
            return f"{mark} {label}: {name:4s} (not initialised by bridge)"
        lo, hi = self.node.limits[name]
        return (f"{mark} {label}: {name:4s} target {math.degrees(self.targets[name]):+7.1f}"
                f"  state {math.degrees(state.get(name, float('nan'))):+7.1f} deg"
                f"  [{math.degrees(lo):+.0f}, {math.degrees(hi):+.0f}]")

    def _draw(self, state, state_ok, status, moving):
        sel = self.node.joints[self.selected].joint_name if self.node.joints else None
        lines = [f"Bridge: {status}",
                 f"Joint states: {'live' if state_ok else 'STALE / none'}",
                 f"Focus: {'yes' if self.focused else 'NO - click here'}", ""]
        for i, j in enumerate(self.node.joints):
            lines.append(self._line(">" if j.joint_name == sel else " ", str(i + 1),
                                    j.joint_name, state))
        if self.node.gripper:
            lines.append(self._line(" ", "G", self.node.gripper.joint_name, state))
        lines += ["", f"MOVING {', '.join(moving)}" if moving else "stopped",
                  "1-4 select  A/D jog  O/C gripper  Space stop  Q quit"]
        self.label.config(text="\n".join(lines),
                          bg="#d8f5d0" if self.focused and state_ok else "#e0e0e0")

    def quit(self):
        self.held.clear()
        self.root.quit()


def main():
    rclpy.init()
    node = JogNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    win = JogWindow(node)
    try:
        win.root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        # Exit leaves the arm where it is; the bridge times out and holds.
        executor.shutdown()
        spin.join(timeout=2.0)
        win.root.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
