from ament_index_python.packages import get_package_share_directory
import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    arm_controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("kalman_arm"), "launch"),
                "/arm_controller.launch.py",
            ]
        )
    )

    new_gripper = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("kalman_arm_controller2"), "launch"),
                "/gripper.launch.py",
            ]
        )
    )

    master = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("kalman_arm"), "launch"),
                "/master.launch.py",
            ]
        )
    )

    servo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("kalman_arm"), "launch"),
                "/servo.launch.py",
            ]
        )
    )

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(
                    get_package_share_directory("kalman_arm_moveit_config"), "launch"
                ),
                "/move_group.launch.py",
            ]
        )
    )

    trajectories = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("kalman_arm"), "launch"),
                "/trajectories.launch.py",
            ]
        )
    )

    can_bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("kalman_arm"), "launch"),
                "/can_bridge.launch.py",
            ]
        )
    )

    return LaunchDescription(
        [arm_controller, 
         new_gripper,
         master, 
         servo, 
         move_group, 
         trajectories, 
         can_bridge]
    )
