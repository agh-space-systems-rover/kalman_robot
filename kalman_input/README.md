# Input

Operator input devices: gamepads and the SpaceMouse.

[`input.launch.py`](./launch/input.launch.py) is the entry point of this module:

- `gamepad_ids` (default: `js0 js1 js2 js3`) - joystick devices in `/dev/input` to read gamepads from; Empty disables gamepads.
- `spacenav` (default: `false`) - whether to start the SpaceMouse driver

## Gamepads

Gamepad control of the wheels, arm and drill that works without the ground station.

Each device from `gamepad_ids` is read by its own `joy_linux_node`, which publishes `sensor_msgs/Joy` on `/gamepads/<id>/joy` and reopens the device when it is plugged in again. The `gamepad` node turns these messages into commands for the subsystems. The ground station only displays the connected gamepads and changes their modes.

Gamepads must use the XInput layout (8 axes and 11 buttons), which means X mode for Logitech gamepads. Other devices, like the SpaceMouse or a gamepad in D mode, are ignored with a warning.

### Modes

Each gamepad has one of the modes:

- none - the default, the gamepad does nothing
- wheels
- arm
- drill

Hold select and press A for wheels, X for arm, Y for drill or B for none. The gamepad does nothing while select is held, and the button that chose the mode is ignored until it is released. The Logitech button cycles through the modes in the order above. Start switches to wheels. The station can set any mode using the `/station/gamepads/set_mode` service.

When multiple gamepads are in the same mode, their inputs are averaged.

### Controls

#### Wheels

- right trigger / left trigger - drive forward / backward
- left stick X - turn
- right stick X - body angle
- left or right shoulder - rotate in place, triggers set the speed
- Y / X - increase / decrease the speed limit
- left / right stick press - horn on the station

#### Arm

- left stick X, left stick Y, right stick Y, right stick X - joints 1-4
- D-pad up / down - joint 5
- right trigger / left trigger - joint 6
- Y / A - open / close the gripper; Hold left shoulder to move only the lower jaw, right shoulder for only the upper jaw, both to move the jaws in opposite directions.
- right / left shoulder - move the joint lock focus on the station when the gripper is not moving
- X / B - fastclick 0 / 255
- D-pad left - toggle the music on the station

Joints locked on the station are not moved.

#### Drill

- left stick Y or D-pad up / down - bridge B
- left stick X or D-pad right / left - bridge C
- B - stop
- X - home
- Y - open tubes on both sites
- A - clean the drill
- left stick press, left trigger, left shoulder - drill, open tubes, close tubes on site 1
- right stick press, right trigger, right shoulder - drill, open tubes, close tubes on site 2

### Code

- [`gamepad.py`](./kalman_input/gamepad.py) - the XInput layout of `sensor_msgs/Joy` and the state of one gamepad
- [`gamepad_node.py`](./kalman_input/gamepad_node.py) - receiving `sensor_msgs/Joy`, switching modes and publishing the state for the station
- [`modes/`](./kalman_input/modes/) - one file per mode; Each mode subclasses `BaseMode` from [`modes/__init__.py`](./kalman_input/modes/__init__.py), which averages the inputs of the gamepads in this mode and calls `update()` at the mode's rate.

To add a mode, add its constant to `GamepadState.msg`, subclass `BaseMode` in a new file and append it to `MODES` in `gamepad_node.py`.

### Interface

- `/gamepads/<id>/joy` (`sensor_msgs/Joy`, subscribed) - published by `joy_linux_node`; A gamepad that does not publish for `timeout` seconds is disconnected.
- `/station/gamepads/state` (`kalman_interfaces/GamepadStates`, transient local) - connected gamepads and their modes; Published on every change and every second.
- `/station/gamepads/set_mode` (`kalman_interfaces/SetGamepadMode`) - changes the mode of a gamepad
- `/station/gamepads/sound` (`std_msgs/String`) - sounds to play on the station: `horn_left`, `horn_right`, `interstellar`
- `/station/arm/joint_locks` (`std_msgs/UInt8`, transient local, subscribed) - bitmask of joints locked on the station; Bit 0 is joint 1.
- `/station/arm/joint_lock_focus` (`std_msgs/UInt8`, transient local) - joint highlighted on the station, from 1 to 6
- `/drive` (`kalman_interfaces/Drive`)
- `/station/arm/fk/command` (`kalman_interfaces/ArmFkCommand`) - only published when a gamepad is in arm mode
- `/gripper/command_velocity_dual` (`std_msgs/Int16MultiArray`) - velocities of the upper and lower jaw in 0.1 deg/s; Only published while the gripper moves.
- `/fastclick` (`std_msgs/UInt8`)
- `/science/drill/b`, `/science/drill/c` (`std_msgs/Int8`), `/science/drill/state` (`std_msgs/UInt8`) - transient local, so that rosbridge receives them even if the station also published there; Only published on change.

Parameters are in [`config/gamepad.yaml`](./config/gamepad.yaml) and [`config/joy_linux.yaml`](./config/joy_linux.yaml).

## SpaceMouse

`spacenav:=true` starts the spacenav node, which is essentially a driver for 3Dconnexion's SpaceMouse. Log messages from the node are throttled to avoid flooding the console.

> [!NOTE]
> Sometimes, for the spacenav node to work, a daemon will have to be started using `sudo spacenavd` command.
> It should get started automatically by `kalman_ws` launch file, but if it doesn't, that's how you fix it.
