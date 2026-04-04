from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def resolve_config_path():
    package_name = "px4nmpc"
    config_relative_path = Path("config") / "quad_x.yaml"
    launch_file = Path(__file__).resolve()

    for ancestor in launch_file.parents:
        source_config = ancestor / "src" / package_name / config_relative_path
        if source_config.exists():
            return source_config

    return launch_file.parents[1] / config_relative_path


def generate_launch_description():
    config_path = resolve_config_path()
    return LaunchDescription(
        [
            Node(
                package="px4nmpc",
                executable="px4nmpc_node",
                name="px4nmpc_node",
                output="screen",
                parameters=[str(config_path)],
            )
        ]
    )
