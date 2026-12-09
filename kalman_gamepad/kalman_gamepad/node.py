import rclpy
from rclpy.node import Node

from kalman_gamepad.gamepad import Gamepad, list_input_devices
from kalman_gamepad.modes import LATCHED, BaseMode
from kalman_gamepad.modes.arm import ArmMode
from kalman_gamepad.modes.drill import DrillMode
from kalman_gamepad.modes.wheels import WheelsMode
from kalman_interfaces.msg import GamepadState, GamepadStates
from kalman_interfaces.srv import SetGamepadMode

# Select cycles through the modes in this order, after none.
MODES: list[type[BaseMode]] = [WheelsMode, ArmMode, DrillMode]
MODE_NAMES = {GamepadState.MODE_NONE: "none"} | {m.mode: m.name for m in MODES}
MODE_CYCLE = list(MODE_NAMES)

# Devices only displayed on the station. They are handled by other nodes.
CUSTOM_NAMES = ["Arduino"]
SPACEMOUSE_NAMES = ["3dconnexion", "spacemouse"]


def get_display_only_type(name: str) -> int | None:
    if any(s in name for s in CUSTOM_NAMES):
        return GamepadState.TYPE_CUSTOM
    if any(s in name.lower() for s in SPACEMOUSE_NAMES):
        return GamepadState.TYPE_SPACEMOUSE
    return None


class GamepadNode(Node):
    def __init__(self):
        super().__init__("gamepad")

        self.pads: dict[str, Gamepad] = {}  # by device ID, e.g. js0
        self.unsupported: dict[str, GamepadState] = {}
        self.other_devices: list[GamepadState] = []
        self.open_failures: dict[str, int] = {}

        self.state_pub = self.create_publisher(
            GamepadStates, "/station/gamepads/state", LATCHED
        )
        self.create_service(
            SetGamepadMode, "/station/gamepads/set_mode", self.set_mode_cb
        )

        self.modes = [mode(self, self.pads) for mode in MODES]

        self.create_timer(1.0, self.scan_devices)
        self.create_timer(0.01, self.read_gamepads)
        self.scan_devices()

    def scan_devices(self):
        joysticks = {}  # ID -> name
        others = {}  # name -> state
        for name, handlers in list_input_devices():
            js_id = next((h for h in handlers if h.startswith("js")), None)
            device_type = get_display_only_type(name)
            if device_type is not None:
                device_id = js_id or next(iter(handlers), name)
                others.setdefault(
                    name, GamepadState(id=device_id, name=name, type=device_type)
                )
            elif js_id is not None:
                joysticks[js_id] = name

        for js_id, name in joysticks.items():
            if js_id not in self.pads and js_id not in self.unsupported:
                self.open_gamepad(js_id, name)

        self.unsupported = {k: v for k, v in self.unsupported.items() if k in joysticks}
        self.open_failures = {
            k: v for k, v in self.open_failures.items() if k in joysticks
        }
        self.other_devices = list(self.unsupported.values()) + list(others.values())

        # Also lets the station notice when this node stops.
        self.publish_state()
        for mode in self.modes:
            mode.on_scan()

    def open_gamepad(self, js_id: str, name: str):
        try:
            pad = Gamepad(f"/dev/input/{js_id}", name)
        except OSError as e:
            # Right after connecting, udev may not have set the permissions yet.
            self.open_failures[js_id] = self.open_failures.get(js_id, 0) + 1
            if self.open_failures[js_id] == 2:
                self.get_logger().error(f"Cannot open {name} ({js_id}): {e}")
            return
        self.open_failures.pop(js_id, None)

        if not pad.is_standard():
            pad.close()
            self.unsupported[js_id] = GamepadState(
                id=js_id, name=name, type=GamepadState.TYPE_UNSUPPORTED
            )
            self.get_logger().warn(
                f"{name} ({js_id}) is not supported. "
                "If it is a gamepad, switch it to XInput mode."
            )
            return

        self.pads[js_id] = pad
        self.get_logger().info(f"Connected {name} ({js_id}).")
        self.publish_state()

    def read_gamepads(self):
        for js_id, pad in list(self.pads.items()):
            try:
                pressed = pad.update()
            except OSError:
                pad.close()
                del self.pads[js_id]
                self.get_logger().info(f"Disconnected {pad.name} ({js_id}).")
                self.publish_state()
                continue

            mode = pad.mode
            for name in pressed:
                if name in ("select", "mode"):
                    mode = MODE_CYCLE[(MODE_CYCLE.index(mode) + 1) % len(MODE_CYCLE)]
                elif name == "start":
                    mode = GamepadState.MODE_WHEELS
            if mode != pad.mode:
                self.set_mode(js_id, mode)

    def set_mode(self, js_id: str, mode: int):
        pad = self.pads[js_id]
        pad.mode = mode
        self.get_logger().info(f"{pad.name} ({js_id}) mode: {MODE_NAMES[mode]}")
        self.publish_state()

    def set_mode_cb(
        self, request: SetGamepadMode.Request, response: SetGamepadMode.Response
    ):
        response.success = request.id in self.pads and request.mode in MODE_NAMES
        if response.success:
            self.set_mode(request.id, request.mode)
        return response

    def publish_state(self):
        pads = [
            GamepadState(
                id=js_id, name=pad.name, type=GamepadState.TYPE_GAMEPAD, mode=pad.mode
            )
            for js_id, pad in self.pads.items()
        ]
        self.state_pub.publish(GamepadStates(gamepads=pads + self.other_devices))


def main():
    try:
        rclpy.init()
        node = GamepadNode()
        rclpy.spin(node)
        node.destroy_node()
        rclpy.shutdown()
    except KeyboardInterrupt:
        pass
