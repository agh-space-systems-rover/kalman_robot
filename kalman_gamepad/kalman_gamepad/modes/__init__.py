from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from kalman_gamepad.gamepad import Gamepad

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class BaseMode:
    """Controls a subsystem using the gamepads that are in this mode.

    Subclasses create their ROS interfaces and state in setup_ros() and send commands
    in update(), which is called at the given rate.
    """

    mode: int  # GamepadState.MODE_*
    name: str
    rate: float  # Hz

    def __init__(self, node: Node, pads: dict[str, Gamepad]):
        self.node = node
        self.pads = pads  # Owned by the node, by device ID.
        self.last_values: dict[str, float] = {}
        self.setup_ros()
        node.create_timer(1 / self.rate, self.update)

    def setup_ros(self):
        pass

    def update(self):
        pass

    def on_scan(self):
        """Called every second, after the node scans the devices."""

    def is_active(self) -> bool:
        return any(pad.mode == self.mode for pad in self.pads.values())

    def read(self, name: str) -> float:
        """Averages an input of all gamepads in this mode."""
        values = [pad.read(name) for pad in self.pads.values() if pad.mode == self.mode]
        return sum(values) / max(len(values), 1)

    def pressed(self, name: str) -> bool:
        """Whether the input went over 0.5 since the last call with the same name."""
        value = self.read(name)
        last_value = self.last_values.get(name, 0.0)
        self.last_values[name] = value
        return value > 0.5 and last_value <= 0.5
