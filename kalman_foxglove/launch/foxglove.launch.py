import os
import shlex
import shutil
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _is_in_distrobox() -> bool:
    return (
        bool(os.environ.get('CONTAINER_ID')) or os.path.exists('/run/.containerenv')
    ) and shutil.which('distrobox-host-exec') is not None


def _command_exists(cmd_prefix: list[str], binary: str) -> bool:
    try:
        result = subprocess.run(
            [*cmd_prefix, 'sh', '-c', f'command -v {shlex.quote(binary)}'],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=5,
        )
        return result.returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def _has_foxglove_uri_handler(cmd_prefix: list[str]) -> bool:
    try:
        result = subprocess.run(
            [*cmd_prefix, 'xdg-mime', 'query', 'default', 'x-scheme-handler/foxglove'],
            capture_output=True,
            text=True,
            timeout=5,
        )
        return result.returncode == 0 and bool(result.stdout.strip())
    except (OSError, subprocess.SubprocessError):
        return False


def _launch_studio(context):
    if LaunchConfiguration('launch_studio').perform(context).lower() not in (
        'true',
        '1',
        'yes',
    ):
        return []

    host = LaunchConfiguration('host').perform(context)
    port = LaunchConfiguration('port').perform(context)
    launch_bridge = LaunchConfiguration('launch_bridge').perform(context).lower() in (
        'true',
        '1',
        'yes',
    )
    studio_cmd = LaunchConfiguration('studio_cmd').perform(context).strip()

    uri = f'foxglove://open?ds=foxglove-websocket&ds.url=ws://{host}:{port}'
    host_prefix = ['distrobox-host-exec'] if _is_in_distrobox() else []

    if studio_cmd:
        cmd = [*host_prefix, *shlex.split(studio_cmd), uri]
    elif _command_exists(host_prefix, 'foxglove-studio'):
        cmd = [*host_prefix, 'foxglove-studio', uri]
    elif _command_exists(host_prefix, 'xdg-open') and _has_foxglove_uri_handler(
        host_prefix
    ):
        cmd = [*host_prefix, 'xdg-open', uri]
    else:
        target = 'host' if host_prefix else 'system'
        return [
            LogInfo(
                msg=(
                    f'Foxglove Studio not found on {target}. '
                    f'Install Foxglove Studio (or pass studio_cmd:=/path/to/binary) '
                    f'or connect manually to ws://{host}:{port}'
                )
            )
        ]

    process = ExecuteProcess(cmd=cmd, output='screen')
    if launch_bridge:
        return [TimerAction(period=1.5, actions=[process])]
    return [process]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('kalman_foxglove'),
        'config',
        'foxglove_bridge.yaml',
    )

    host_arg = DeclareLaunchArgument(
        'host',
        default_value='localhost',
        description='Host address for Foxglove Studio to connect to.',
    )
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='8765',
        description='WebSocket port for Foxglove Studio to connect to.',
    )
    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Foxglove Bridge YAML config.',
    )
    launch_bridge_arg = DeclareLaunchArgument(
        'launch_bridge',
        default_value='true',
        description='Start foxglove_bridge node.',
    )
    launch_studio_arg = DeclareLaunchArgument(
        'launch_studio',
        default_value='true',
        description='Launch the Foxglove Studio desktop app on the host and auto-connect.',
    )
    studio_cmd_arg = DeclareLaunchArgument(
        'studio_cmd',
        default_value='',
        description=(
            'Optional override command/path for Foxglove Studio on the host '
            '(e.g. an AppImage path). Leave empty to auto-detect.'
        ),
    )

    bridge = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        condition=IfCondition(LaunchConfiguration('launch_bridge')),
        parameters=[
            LaunchConfiguration('config_file'),
            {'port': ParameterValue(LaunchConfiguration('port'), value_type=int)},
        ],
        output='screen',
    )

    return LaunchDescription([
        host_arg,
        port_arg,
        config_arg,
        launch_bridge_arg,
        launch_studio_arg,
        studio_cmd_arg,
        bridge,
        OpaqueFunction(function=_launch_studio),
    ])
