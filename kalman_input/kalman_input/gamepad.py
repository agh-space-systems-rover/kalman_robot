import math

from sensor_msgs.msg import Joy

# sensor_msgs/Joy layout of XInput gamepads published by joy_linux,
# e.g. Logitech F710 in X mode. joy_linux inverts all axes.
LEFT_X = 0
LEFT_Y = 1
LEFT_TRIGGER = 2
RIGHT_X = 3
RIGHT_Y = 4
RIGHT_TRIGGER = 5
DPAD_X = 6
DPAD_Y = 7
NUM_AXES = 8

A_BUTTON = 0
B_BUTTON = 1
X_BUTTON = 2
Y_BUTTON = 3
LEFT_SHOULDER = 4
RIGHT_SHOULDER = 5
SELECT = 6
START = 7
MODE = 8
LEFT_STICK = 9
RIGHT_STICK = 10
NUM_BUTTONS = 11

# Applied to the sticks and to the 0-1 trigger travel, like in the old kalman_gs
# gamepad code. joy_linux would apply it to the -1 to 1 trigger axis instead.
DEADZONE = 0.04

# Input names and value ranges are the same as in the old kalman_gs gamepad code.
STICKS = {
    "left-x": (LEFT_X, -1),  # right is positive
    "left-y": (LEFT_Y, 1),  # up is positive
    "right-x": (RIGHT_X, -1),
    "right-y": (RIGHT_Y, 1),
}
TRIGGERS = {  # 0 to 1
    "left-trigger": LEFT_TRIGGER,
    "right-trigger": RIGHT_TRIGGER,
}
DPAD = {  # 0 or 1
    "dpad-up": (DPAD_Y, 1),
    "dpad-down": (DPAD_Y, -1),
    "dpad-left": (DPAD_X, 1),
    "dpad-right": (DPAD_X, -1),
}
BUTTONS = {
    "a-button": A_BUTTON,
    "b-button": B_BUTTON,
    "x-button": X_BUTTON,
    "y-button": Y_BUTTON,
    "left-shoulder": LEFT_SHOULDER,
    "right-shoulder": RIGHT_SHOULDER,
    "left-stick": LEFT_STICK,
    "right-stick": RIGHT_STICK,
    "select": SELECT,
    "start": START,
    "mode": MODE,
}


def apply_deadzone(value: float) -> float:
    return math.copysign(max(abs(value) - DEADZONE, 0.0), value) / (1 - DEADZONE)


def is_supported(msg: Joy) -> bool:
    """Whether the message comes from a gamepad with the XInput layout."""
    return len(msg.axes) == NUM_AXES and len(msg.buttons) == NUM_BUTTONS


class Gamepad:
    """Latest state of one gamepad, readable by the input names."""

    def __init__(self):
        self.mode = 0  # GamepadState.MODE_*, managed by GamepadNode
        self.axes = [0.0] * NUM_AXES
        self.buttons = [0] * NUM_BUTTONS

        # joy_linux reports 0 for axes until they move, which is a half-pressed
        # trigger. Buttons held while connecting are ignored until released.
        self.moved_axes: set[int] = set()
        self.released_buttons: set[int] = set()

    @property
    def choosing_mode(self) -> bool:
        """Whether select is held, so that A, B, X or Y chooses the mode."""
        return self.button("select") > 0

    def update(self, msg: Joy) -> list[str]:
        """Stores the message and returns the names of newly pressed buttons."""
        was_choosing_mode = self.choosing_mode
        was_pressed = {name for name in BUTTONS if self.button(name)}
        self.axes = list(msg.axes)
        self.buttons = list(msg.buttons)
        self.moved_axes.update(i for i, value in enumerate(self.axes) if value != 0)
        self.released_buttons.update(
            i for i, value in enumerate(self.buttons) if value == 0
        )
        if was_choosing_mode and not self.choosing_mode:
            # The button that chose the mode must not act in it until released.
            self.released_buttons.difference_update(
                i for i, value in enumerate(self.buttons) if value != 0
            )
        return [
            name for name in BUTTONS if self.button(name) and name not in was_pressed
        ]

    def read(self, name: str) -> float:
        """Reads an input named like in STICKS, TRIGGERS, DPAD or BUTTONS."""
        # The gamepad does nothing while choosing the mode.
        if self.choosing_mode:
            return 0.0

        if name in STICKS:
            axis, sign = STICKS[name]
            return apply_deadzone(sign * self.axes[axis])

        if name in TRIGGERS:
            axis = TRIGGERS[name]
            if axis not in self.moved_axes:
                return 0.0
            return apply_deadzone(0.5 - self.axes[axis] * 0.5)

        if name in DPAD:
            axis, direction = DPAD[name]
            return 1.0 if self.axes[axis] * direction > 0.5 else 0.0

        return self.button(name)

    def button(self, name: str) -> float:
        """Reads a button named like in BUTTONS, ignoring the mode choice."""
        button = BUTTONS[name]
        if button not in self.released_buttons:
            return 0.0
        return float(self.buttons[button])
