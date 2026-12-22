import os

from ament_index_python import get_package_prefix, get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def get_yaml_params(name: str) -> str:
    return str(get_package_share_path("kalman_input") / "config" / f"{name}.yaml")


def launch_gamepads(gamepad_ids: list[str]):
    return [
        Node(
            package="joy_linux",
            executable="joy_linux_node",
            namespace=f"gamepads/{gamepad_id}",
            parameters=[
                get_yaml_params("joy_linux"),
                {"dev": f"/dev/input/{gamepad_id}"},
            ],
        )
        for gamepad_id in gamepad_ids
    ] + [
        Node(
            package="kalman_input",
            executable="gamepad",
            parameters=[get_yaml_params("gamepad"), {"gamepad_ids": gamepad_ids}],
        ),
    ]


def launch_spacenav():
    throttle_output = (
        get_package_prefix("kalman_input") + "/lib/kalman_input/throttle_output"
    )

    os.makedirs("/tmp/kalman", exist_ok=True)
    with open("/tmp/kalman/spacenav", "w") as f:
        f.write("#!/bin/bash\n")
        f.write(throttle_output + " 10 $@\n")

    # Make /tmp/silent-run.sh executable
    os.chmod("/tmp/kalman/spacenav", 0o755)

    return [
        Node(
            package="spacenav",
            executable="spacenav_node",
            output="screen",
            prefix="/tmp/kalman/spacenav",
        ),
    ]


def launch_setup(context):
    gamepad_ids = [
        x
        for x in LaunchConfiguration("gamepad_ids").perform(context).split(" ")
        if x != ""
    ]
    spacenav = LaunchConfiguration("spacenav").perform(context).lower() == "true"

    actions = []
    if gamepad_ids:
        actions += launch_gamepads(gamepad_ids)
    if spacenav:
        actions += launch_spacenav()
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gamepad_ids",
                default_value="js0 js1 js2 js3",
                description="Space-separated IDs of the joystick devices in /dev/input to read gamepads from. Empty disables gamepads.",
            ),
            DeclareLaunchArgument(
                "spacenav",
                default_value="false",
                choices=["true", "false"],
                description="Start the SpaceMouse driver.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
