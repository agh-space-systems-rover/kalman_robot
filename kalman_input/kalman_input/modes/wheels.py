import math

from std_msgs.msg import String

from kalman_input.modes import BaseMode
from kalman_interfaces.msg import Drive, GamepadState

SPEED_FACTOR_RATE_OF_CHANGE = 0.5
MIN_SPEED_FACTOR = 0.2


class WheelsMode(BaseMode):
    mode = GamepadState.MODE_WHEELS
    name = "wheels"
    rate = 30

    def setup_ros(self):
        self.rotation_speed = self.node.declare_parameter("rotation_speed", math.pi / 2)
        self.turn_radius = self.node.declare_parameter("turn_radius", 0.75)

        self.speed_factor = MIN_SPEED_FACTOR
        self.last_drive = (0.0, 0.0, 0.0, 0.0)
        self.last_horns = {"left-stick": 0.0, "right-stick": 0.0}

        self.drive_pub = self.node.create_publisher(Drive, "drive", 10)
        self.sound_pub = self.node.create_publisher(
            String, "station/gamepads/sound", 10
        )

    def update(self):
        speed = self.read("right-trigger") - self.read("left-trigger")
        turn = self.read("left-x")
        angle = self.read("right-x")
        shoulder = self.read("left-shoulder") > 0 or self.read("right-shoulder") > 0
        change_speed = self.read("y-button") - self.read("x-button")

        # Only when all the gamepads in this mode press the stick.
        for name, sound in (("left-stick", "horn_left"), ("right-stick", "horn_right")):
            value = self.read(name)
            if value == 1 and self.last_horns[name] == 0:
                self.sound_pub.publish(String(data=sound))
            self.last_horns[name] = value

        self.speed_factor += change_speed * SPEED_FACTOR_RATE_OF_CHANGE / self.rate
        self.speed_factor = max(MIN_SPEED_FACTOR, min(1.0, self.speed_factor))
        speed *= self.speed_factor

        msg = Drive(
            speed=speed,
            inv_radius=-turn / self.turn_radius.value,
            sin_angle=-angle,
            rotation=-speed * self.rotation_speed.value if shoulder else 0.0,
        )
        if shoulder and msg.rotation == 0:
            msg.rotation = 0.0001

        values = (msg.speed, msg.inv_radius, msg.sin_angle, msg.rotation)
        if not any(values) and not any(self.last_drive):
            return
        self.last_drive = values
        self.drive_pub.publish(msg)
