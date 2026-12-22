import time
from functools import partial

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Joy

from kalman_input.gamepad import Gamepad, is_supported
from kalman_input.modes import LATCHED, BaseMode
from kalman_input.modes.arm import ArmMode
from kalman_input.modes.drill import DrillMode
from kalman_input.modes.wheels import WheelsMode
from kalman_interfaces.msg import GamepadState, GamepadStates
from kalman_interfaces.srv import SetGamepadMode

# The Logitech button cycles through the modes in this order, after none.
MODES: list[type[BaseMode]] = [WheelsMode, ArmMode, DrillMode]
MODE_NAMES = {GamepadState.MODE_NONE: "none"} | {m.mode: m.name for m in MODES}
MODE_CYCLE = list(MODE_NAMES)
# Chosen while select is held.
MODE_BUTTONS = {
    "a-button": GamepadState.MODE_WHEELS,
    "x-button": GamepadState.MODE_ARM,
    "y-button": GamepadState.MODE_DRILL,
    "b-button": GamepadState.MODE_NONE,
}


class GamepadNode(Node):
    def __init__(self):
        super().__init__("gamepad")

        self.gamepad_ids = self.declare_parameter("gamepad_ids", ["js0"])
        self.timeout = self.declare_parameter("timeout", 0.5)

        self.pads: dict[str, Gamepad] = {}  # connected gamepads by ID
        self.last_msg_times: dict[str, float] = {}
        self.unsupported: set[str] = set()

        self.state_pub = self.create_publisher(
            GamepadStates, "station/gamepads/state", LATCHED
        )
        self.create_service(
            SetGamepadMode, "station/gamepads/set_mode", self.set_mode_cb
        )
        for gamepad_id in self.gamepad_ids.value:
            self.create_subscription(
                Joy, f"gamepads/{gamepad_id}/joy", partial(self.joy_cb, gamepad_id), 10
            )

        self.modes = [mode(self, self.pads) for mode in MODES]

        # Also lets the station notice when this node stops.
        self.create_timer(1.0, self.publish_state)
        self.create_timer(0.1, self.remove_disconnected)
        self.publish_state()

    def joy_cb(self, gamepad_id: str, msg: Joy):
        self.last_msg_times[gamepad_id] = time.monotonic()

        if not is_supported(msg):
            if gamepad_id not in self.unsupported:
                self.unsupported.add(gamepad_id)
                self.get_logger().warn(
                    f"{gamepad_id} is not supported, because it has {len(msg.axes)} "
                    f"axes and {len(msg.buttons)} buttons. "
                    "If it is a Logitech gamepad, switch it to X mode."
                )
            return

        pad = self.pads.get(gamepad_id)
        if pad is None:
            pad = Gamepad()
            self.pads[gamepad_id] = pad
            self.get_logger().info(f"Connected {gamepad_id}.")
            self.publish_state()

        mode = pad.mode
        for name in pad.update(msg):
            if pad.choosing_mode and name in MODE_BUTTONS:
                mode = MODE_BUTTONS[name]
            elif name == "mode":
                mode = MODE_CYCLE[(MODE_CYCLE.index(mode) + 1) % len(MODE_CYCLE)]
            elif name == "start":
                mode = GamepadState.MODE_WHEELS
        if mode != pad.mode:
            self.set_mode(gamepad_id, mode)

    def remove_disconnected(self):
        # joy_linux stops publishing when the gamepad is disconnected.
        now = time.monotonic()
        for gamepad_id, last_msg_time in list(self.last_msg_times.items()):
            if now - last_msg_time < self.timeout.value:
                continue
            del self.last_msg_times[gamepad_id]
            self.unsupported.discard(gamepad_id)
            if self.pads.pop(gamepad_id, None) is not None:
                self.get_logger().info(f"Disconnected {gamepad_id}.")
                self.publish_state()

    def set_mode(self, gamepad_id: str, mode: int):
        self.pads[gamepad_id].mode = mode
        self.get_logger().info(f"{gamepad_id} mode: {MODE_NAMES[mode]}")
        self.publish_state()

    def set_mode_cb(
        self, request: SetGamepadMode.Request, response: SetGamepadMode.Response
    ):
        response.success = request.id in self.pads and request.mode in MODE_NAMES
        if response.success:
            self.set_mode(request.id, request.mode)
        return response

    def publish_state(self):
        self.state_pub.publish(
            GamepadStates(
                gamepads=[
                    GamepadState(id=gamepad_id, mode=pad.mode)
                    for gamepad_id, pad in self.pads.items()
                ]
            )
        )


def main():
    try:
        rclpy.init()
        node = GamepadNode()
        rclpy.spin(node)
        node.destroy_node()
        rclpy.shutdown()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
