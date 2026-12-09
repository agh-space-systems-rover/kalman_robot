import math

from std_msgs.msg import Int8, UInt8

from kalman_gamepad.modes import LATCHED, BaseMode
from kalman_interfaces.msg import GamepadState

MAX_SPEED = 100


class DrillState:
    STOP = 0
    DRILLING_SITE_1 = 1
    DRILLING_SITE_2 = 2
    HOME = 3
    CLOSING_TUBES_SITE_1 = 4
    CLOSING_TUBES_SITE_2 = 5
    CLEANING_DRILL = 6
    OPENING_TUBES_SITE_1 = 7
    OPENING_TUBES_SITE_2 = 8
    OPENING_TUBES_BOTH_SITES = 9


# If multiple inputs are pressed at once, the first one selects the state.
STATE_INPUTS = [
    ("b-button", DrillState.STOP),
    ("x-button", DrillState.HOME),
    ("y-button", DrillState.OPENING_TUBES_BOTH_SITES),
    ("a-button", DrillState.CLEANING_DRILL),
    ("left-stick", DrillState.DRILLING_SITE_1),
    ("left-trigger", DrillState.OPENING_TUBES_SITE_1),
    ("left-shoulder", DrillState.CLOSING_TUBES_SITE_1),
    ("right-stick", DrillState.DRILLING_SITE_2),
    ("right-trigger", DrillState.OPENING_TUBES_SITE_2),
    ("right-shoulder", DrillState.CLOSING_TUBES_SITE_2),
]


class DrillMode(BaseMode):
    mode = GamepadState.MODE_DRILL
    name = "drill"
    rate = 10

    def setup_ros(self):
        self.last_bridge_b = 0
        self.last_bridge_c = 0

        # Latched, because rosbridge subscribes with transient local durability
        # after the station has published on these topics too.
        self.bridge_b_pub = self.node.create_publisher(
            Int8, "/science/drill/b", LATCHED
        )
        self.bridge_c_pub = self.node.create_publisher(
            Int8, "/science/drill/c", LATCHED
        )
        self.state_pub = self.node.create_publisher(
            UInt8, "/science/drill/state", LATCHED
        )

    def update(self):
        bridge_b = self.dpad_speed("dpad-up", "dpad-down")
        if bridge_b is None:
            bridge_b = self.stick_speed("left-y")
        bridge_c = self.dpad_speed("dpad-right", "dpad-left")
        if bridge_c is None:
            bridge_c = self.stick_speed("left-x")

        if bridge_b != self.last_bridge_b:
            self.bridge_b_pub.publish(Int8(data=bridge_b))
            self.last_bridge_b = bridge_b
        if bridge_c != self.last_bridge_c:
            self.bridge_c_pub.publish(Int8(data=bridge_c))
            self.last_bridge_c = bridge_c

        requested_state = None
        for name, state in STATE_INPUTS:
            if self.pressed(name) and requested_state is None:
                requested_state = state
        if requested_state is not None:
            self.state_pub.publish(UInt8(data=requested_state))

    def dpad_speed(self, positive: str, negative: str) -> int | None:
        positive_pressed = self.read(positive) > 0
        negative_pressed = self.read(negative) > 0
        if positive_pressed == negative_pressed:
            return None
        return MAX_SPEED if positive_pressed else -MAX_SPEED

    def stick_speed(self, name: str) -> int:
        speed = math.floor(self.read(name) * MAX_SPEED + 0.5)
        return max(-MAX_SPEED, min(MAX_SPEED, speed))
