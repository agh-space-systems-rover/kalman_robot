from std_msgs.msg import String, UInt8

from kalman_gamepad.modes import LATCHED, BaseMode
from kalman_interfaces.msg import ArmFkCommand, GamepadState

# Zero commands sent after the last gamepad leaves the arm mode.
# joint_republisher drops some of them, because it throttles to 10 Hz too.
STOP_TICKS = 10


class ArmMode(BaseMode):
    mode = GamepadState.MODE_ARM
    name = "arm"
    rate = 10

    def setup_ros(self):
        self.joint_locks = 0  # bit 0 is joint 1
        self.lock_focus = 1
        self.stop_ticks = 0

        self.fk_pub = self.node.create_publisher(
            ArmFkCommand, "/station/arm/fk/command", 10
        )
        self.fastclick_pub = self.node.create_publisher(UInt8, "/fastclick", 10)
        self.lock_focus_pub = self.node.create_publisher(
            UInt8, "/station/arm/joint_lock_focus", LATCHED
        )
        self.sound_pub = self.node.create_publisher(
            String, "/station/gamepads/sound", 10
        )
        self.node.create_subscription(
            UInt8, "/station/arm/joint_locks", self.joint_locks_cb, LATCHED
        )

    def on_scan(self):
        self.lock_focus_pub.publish(UInt8(data=self.lock_focus))

    def joint_locks_cb(self, msg: UInt8):
        self.joint_locks = msg.data

    def update(self):
        joints = [
            self.read("left-x"),
            self.read("left-y"),
            self.read("right-y"),
            self.read("right-x"),
            self.read("dpad-up") - self.read("dpad-down"),
            self.read("right-trigger") - self.read("left-trigger"),
        ]
        joints = [
            0.0 if self.joint_locks & (1 << i) else joint
            for i, joint in enumerate(joints)
        ]
        gripper = self.read("y-button") - self.read("a-button")

        focus = self.lock_focus
        if self.pressed("right-shoulder"):
            focus = focus % 6 + 1
        if self.pressed("left-shoulder"):
            focus = (focus + 4) % 6 + 1
        if focus != self.lock_focus:
            self.lock_focus = focus
            self.lock_focus_pub.publish(UInt8(data=focus))

        if self.pressed("x-button"):
            self.fastclick_pub.publish(UInt8(data=0))
        if self.pressed("b-button"):
            self.fastclick_pub.publish(UInt8(data=255))
        if self.pressed("dpad-left"):
            self.sound_pub.publish(String(data="interstellar"))

        if self.is_active():
            self.stop_ticks = STOP_TICKS
        elif self.stop_ticks > 0:
            self.stop_ticks -= 1
        else:
            return
        self.fk_pub.publish(
            ArmFkCommand(
                joint_1=joints[0],
                joint_2=joints[1],
                joint_3=joints[2],
                joint_4=joints[3],
                joint_5=joints[4],
                joint_6=joints[5],
                gripper=gripper,
            )
        )
