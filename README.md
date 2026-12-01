# ADEEPT keyboard jog (ROS 2 Humble)

```
Keyboard window ─► keyboard_joint_jog ─► /arm/joint_command (rad)
                                              │
                                        serial_bridge ─► USB ─► ServoSerial.ino ─► servos
                                              │
                         /joint_states (ESTIMATED: last ACKed setpoint, rad)
                                              │
                           robot_state_publisher + adeept_urdf ─► /tf ─► RViz
```

| Package | Contents |
|---|---|
| `adeept_hardware` | `serial_bridge` node, `config/servo_calibration.yaml`, calibration + serial protocol modules, tests |
| `adeept_teleop` | `keyboard_joint_jog` node (Tk window), `launch/keyboard_jog.launch.py` |

`/joint_states` contains **commanded setpoints the board acknowledged**, not
measured angles. The AD002 servos have no feedback, so if RViz matches the arm,
that does not prove the arm actually tracked the command.

## Build (inside the `ros2-dev` container)

```bash
# inside the container (see docker run below; this folder is mounted
# into the workspace as src/adeept_jog, next to adeept_urdf)
sudo apt install -y python3-serial      # not in the image yet; or: pip3 install pyserial
cd /workspace && colcon build --symlink-install --packages-up-to adeept_teleop
source install/setup.bash
```

Docker flags needed for the GUI windows and the Arduino port:

```bash
xhost +local:docker
docker run -it --rm \
  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v ~/ros2_ws:/workspace \
  -v /home/edantop/machine_files/ApplProgEng/TEST_ADEEPT_FILES/ros2:/workspace/src/adeept_jog \
  --device /dev/ttyACM0 --group-add 20 \
  ros2-dev:latest bash          # 20 = host dialout group
```

## Run

```bash
# 1. Mock (no hardware): all joints simulated
ros2 launch adeept_teleop keyboard_jog.launch.py

# 2. Hardware: only joints with enabled: true in the calibration are commanded
ros2 launch adeept_teleop keyboard_jog.launch.py mock:=false armed:=true port:=/dev/ttyACM0
```

Click the **ADEEPT keyboard jog** window. It turns green when it has focus and
is receiving joint states.

| Key | Action |
|---|---|
| 1–4 | select A0 / A1 / A2 / A3 |
| A / D (hold) | jog − / + at `jog_speed_deg_s` (default 10°/s) |
| Space | stop |
| Q / Esc | quit (arm stays where it is) |

Do **not** run `joint_state_publisher_gui` together with this launch file.
`serial_bridge` must be the only source of `/joint_states`.

### Safety behaviour

| Event | Result |
|---|---|
| key release, Space, window focus lost | targets stop changing |
| teleop quits/crashes (no command for 0.5 s) | bridge holds the current position |
| target outside `min_deg..max_deg` | rejected before it reaches the serial port |
| missing/wrong ACK, USB unplugged | **FAULT** latched, serial commands stop, `/joint_states` stops, restart required |
| `mock:=false` without `armed:=true` | bridge refuses to open the port |
| bridge startup | sends `start_deg` per enabled joint. **Place the arm in that pose first.** |

Bridge status: `ros2 topic echo /arm/bridge_status`

## What was tested (in ros2-dev, Humble)

- 11 unit tests: degree↔radian mapping (+5° = +0.0872665 rad), limits, ACK parsing.
- Mock launch under Xvfb with simulated key presses:
  - D held 2 s → A0 +20°; no drift after release.
  - Key 2 + A → A1 −10°; jogging clamps at +30°.
  - A4 mimic TF is published; one `/joint_states` publisher.
  - Q exits cleanly.
- Fake board on a pty that replays the firmware protocol:
  - `PING`/`READY` handshake, then `S1,90`, `S1,89`, … at 1° steps.
  - Disabled A1 is ignored.
  - Missing ACK → FAULT, `/joint_states` stops.
- **Not tested:** the real Arduino/servos, RViz display, focus-loss handling
  (needs a second window).

## Next steps

### Group B: calibrate one joint (do this before any hardware run)
1. Confirm servo→joint mapping. The calibration assumes servo 1→A0 (base),
   2→A1, 3→A2, 4→A3, 5→A5 (gripper).
2. For A0 only: find `zero_deg` (servo command where the arm matches URDF q=0 in
   `joint_state_publisher_gui`), `direction`, safe `min_deg`/`max_deg`, and the
   `start_deg` pose you can reliably place the arm in. Edit
   `adeept_hardware/config/servo_calibration.yaml`.
3. First hardware run: support the arm, external servo supply with common
   ground, Arduino Serial Monitor closed. Press D briefly. The joint must move
   in the same direction as RViz. If not, flip `direction`.
4. Then enable A1, A2, A3 one at a time (`enabled: true`), repeating step 2.

### Group A: fix the URDF (`adeept_urdf`)
- All joint limits are ±6.2832 rad (SolidWorks export defaults). Set real limits
  that match the calibrated `min_deg`/`max_deg`.
- A0 and A3 are `continuous`. A servo joint has limits, so change them to `revolute`.
- A3's axis is oblique (`-0.0588 0.6663 -0.7434`). Check that this is really the wrist axis.
- A4 mimics A5 with multiplier −1. Verify this against the finger gearing.
- Add a fixed `tool_tip` frame at the scoring point.

### Firmware (Group B, before multi-joint use)
- Add a watchdog: if no command arrives for ~1 s, stop moving (detach or hold)
  and report it.
- Add a startup/arming handshake so a reset of the board (it resets whenever the
  port opens) can't move servos to unexpected positions.

### After single-joint jogging passes
- Gripper control with its own calibration (A5 is held fixed for now).
- MoveIt config + Servo replacing the direct jog path, joystick input, game layer
  (see NEXT_STEPS.md "Later milestones").
