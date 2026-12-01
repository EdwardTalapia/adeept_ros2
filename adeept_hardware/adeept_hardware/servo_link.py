"""Line protocol for ServoSerial.ino (no ROS).

  PC: PING\\n     -> board: READY\\n
  PC: S1,120\\n   -> board: OK 1 120\\n   (or ERR format / ERR range / ERR length)
"""
import time


class LinkError(RuntimeError):
    """Any protocol failure. The caller must latch a fault; never auto-retry."""


class ServoLink:
    def __init__(self, port):
        """`port` is an open pyserial.Serial (or anything with write/readline)."""
        self._port = port

    def handshake(self, reset_wait_s=2.0, timeout_s=3.0):
        # Opening the port resets an UNO; its boot "READY" may arrive late.
        time.sleep(reset_wait_s)
        self._port.reset_input_buffer()
        self._port.write(b"PING\n")
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self._readline() == "READY":
                self._port.reset_input_buffer()  # drop a possible second READY
                return
        raise LinkError("no READY from board (wrong port, firmware or baud?)")

    def send(self, servo_id, deg):
        deg = int(deg)
        self._port.write(f"S{servo_id},{deg}\n".encode("ascii"))
        reply = self._readline()
        if reply != f"OK {servo_id} {deg}":
            raise LinkError(f"S{servo_id},{deg}: expected ACK, got {reply!r}")

    def close(self):
        self._port.close()

    def _readline(self):
        return self._port.readline().decode("ascii", errors="replace").strip()


class MockLink:
    """Accepts every command instantly. Used for offline/RViz-only testing."""

    def handshake(self, **_):
        pass

    def send(self, servo_id, deg):
        pass

    def close(self):
        pass
