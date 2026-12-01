"""serial_bridge: /arm/joint_command (radians) -> ServoSerial firmware -> /joint_states.

/joint_states carries ESTIMATED ACCEPTED SETPOINTS (last ACKed command), not
measured angles. AD002 servos have no position feedback.

Parameters
  calibration_file  path to servo_calibration.yaml (required)
  mock              true (default): no serial port, every joint simulated
  armed             must be true to open the real port (hardware mode only)
  port, baud        /dev/ttyACM0, 115200
  ack_timeout_s     0.25   serial read/write timeout per command
  command_timeout_s 0.5    no /arm/joint_command for this long -> hold position
  loop_hz           50     serial worker rate
  publish_hz        20     /joint_states rate

Safety behaviour
  * Out-of-range targets are rejected before anything reaches the serial port.
  * Motion is rate-limited per joint to max_speed_deg_s from the calibration.
  * Missing/wrong ACK or disconnect -> FAULT latched, commands stop,
    /joint_states stops (stale). Restart the node to re-arm; no auto-retry.
  * Hardware mode publishes only joints it has initialised (start_deg ACKed);
    uninitialised joints are never fabricated.
"""
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from adeept_hardware.calibration import load_calibration
from adeept_hardware.servo_link import LinkError, MockLink, ServoLink

RANGE_TOLERANCE_DEG = 0.5  # absorbs float error from the teleop's radian clamp


class SerialBridge(Node):
    def __init__(self):
        super().__init__("serial_bridge")
        p = self.declare_parameter
        cal_file = p("calibration_file", "").value
        self.mock = p("mock", True).value
        self.armed = p("armed", False).value
        self.port_name = p("port", "/dev/ttyACM0").value
        self.baud = p("baud", 115200).value
        self.ack_timeout = p("ack_timeout_s", 0.25).value
        self.command_timeout = p("command_timeout_s", 0.5).value
        self.loop_hz = p("loop_hz", 50.0).value
        publish_hz = p("publish_hz", 20.0).value

        if not cal_file:
            raise RuntimeError("parameter calibration_file is required")
        cal = load_calibration(cal_file)
        # Mock simulates everything; hardware commands only enabled servos.
        self.joints = {j.joint_name: j for j in cal if self.mock or j.enabled}

        self._lock = threading.Lock()
        self._targets = {}          # joint -> target servo deg (float)
        self._last_cmd_time = 0.0
        self._accepted = {}         # joint -> last ACKed servo deg (int)
        self._state = "STARTING"
        self._stop = threading.Event()
        self._warned = set()

        self.state_pub = self.create_publisher(JointState, "joint_states", 10)
        self.status_pub = self.create_publisher(String, "arm/bridge_status", 10)
        self.create_subscription(JointState, "arm/joint_command", self._on_command, 10)
        self.create_timer(1.0 / publish_hz, self._publish_state)
        self.create_timer(0.5, self._publish_status)

        if not self.mock and not self.armed:
            self._set_state("DISARMED: hardware mode needs armed:=true")
            return
        if not self.joints:
            self._set_state("IDLE: no joints enabled in calibration")
            return
        self._worker = threading.Thread(target=self._run, daemon=True)
        self._worker.start()

    # ---------------------------------------------------------------- ROS side
    def _on_command(self, msg):
        if len(msg.name) != len(msg.position):
            self._warn_once("len", "joint_command name/position length mismatch; ignored")
            return
        updates = {}
        for name, q in zip(msg.name, msg.position):
            j = self.joints.get(name)
            if j is None:
                continue  # not enabled / unknown joint: ignore silently
            deg = j.rad_to_deg(q)
            if not (j.min_deg - RANGE_TOLERANCE_DEG <= deg <= j.max_deg + RANGE_TOLERANCE_DEG):
                self._warn_once(f"range-{name}",
                                f"{name}: target {deg:.1f} deg outside "
                                f"[{j.min_deg}, {j.max_deg}]; rejected")
                continue
            updates[name] = min(max(deg, j.min_deg), j.max_deg)
        with self._lock:
            self._targets.update(updates)
            self._last_cmd_time = time.monotonic()

    def _publish_state(self):
        with self._lock:
            if not self._state.startswith(("READY", "HOLD")):
                return  # stale / fault / starting: publish nothing
            accepted = dict(self._accepted)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(accepted)
        msg.position = [self.joints[n].deg_to_rad(d) for n, d in accepted.items()]
        self.state_pub.publish(msg)

    def _publish_status(self):
        mode = "MOCK" if self.mock else "HW"
        with self._lock:
            text = f"{mode} {self._state}"
        self.status_pub.publish(String(data=text))

    def _set_state(self, state):
        with self._lock:
            changed = state != self._state
            self._state = state
        if not changed:
            return
        # rclpy forbids changing severity at one call site, so use two calls.
        if state.startswith(("FAULT", "DISARMED")):
            self.get_logger().error(f"state -> {state}")
        else:
            self.get_logger().info(f"state -> {state}")

    def _warn_once(self, key, text):
        if key not in self._warned:
            self._warned.add(key)
            self.get_logger().warn(text)

    # ------------------------------------------------------------ serial side
    def _open_link(self):
        if self.mock:
            return MockLink()
        import serial  # pyserial; only needed for hardware
        port = serial.Serial(self.port_name, self.baud,
                             timeout=self.ack_timeout, write_timeout=self.ack_timeout)
        return ServoLink(port)

    def _run(self):
        link = None
        try:
            link = self._open_link()
            link.handshake()
            # Initialise each joint at its KNOWN start pose (attaches the servo).
            commanded = {}
            for name, j in self.joints.items():
                link.send(j.servo_id, j.start_deg)
                commanded[name] = float(j.start_deg)
                with self._lock:
                    self._accepted[name] = j.start_deg
                    self._targets[name] = float(j.start_deg)
            self._set_state("READY")

            period = 1.0 / self.loop_hz
            last = time.monotonic()
            while not self._stop.is_set():
                time.sleep(period)
                now = time.monotonic()
                dt, last = min(now - last, 0.1), now
                with self._lock:
                    stale = now - self._last_cmd_time > self.command_timeout
                    targets = dict(self._targets)
                if stale:
                    # No live input: freeze targets where the arm is now.
                    targets = commanded.copy()
                    with self._lock:
                        self._targets.update(targets)
                self._set_state("HOLD (no command input)" if stale else "READY")

                for name, j in self.joints.items():
                    err = targets[name] - commanded[name]
                    step = j.max_speed_deg_s * dt
                    commanded[name] += max(-step, min(step, err))
                    deg = int(round(commanded[name]))
                    with self._lock:
                        unchanged = deg == self._accepted[name]
                    if unchanged:
                        continue
                    link.send(j.servo_id, deg)  # raises LinkError on bad ACK
                    with self._lock:
                        self._accepted[name] = deg
        except (LinkError, OSError, ImportError) as e:  # SerialException is an OSError
            self._set_state(f"FAULT: {e} -- restart bridge to re-arm")
        finally:
            if link is not None:
                try:
                    link.close()
                except OSError:
                    pass

    def destroy_node(self):
        self._stop.set()
        super().destroy_node()


def main():
    rclpy.init()
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
