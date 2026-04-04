from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_path = Path(__file__).resolve().parents[1] / "config" / "quad_x.yaml"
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
