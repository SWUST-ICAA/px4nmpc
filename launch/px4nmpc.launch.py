from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def resolve_config_path(filename: str) -> Path:
    package_name = "px4nmpc"
    config_relative_path = Path("config") / filename
    launch_file = Path(__file__).resolve()

    for ancestor in launch_file.parents:
        source_config = ancestor / "src" / package_name / config_relative_path
        if source_config.exists():
            return source_config

    return launch_file.parents[1] / config_relative_path


def generate_launch_description():
    controller_config_path = resolve_config_path("quad_x.yaml")
    planner_config_path = resolve_config_path("planner.yaml")

    return LaunchDescription(
        [
            Node(
                package="px4nmpc",
                executable="px4nmpc_node",
                name="px4nmpc_node",
                output="screen",
                parameters=[str(controller_config_path)],
            ),
            Node(
                package="px4nmpc",
                executable="trajectory_planner_node.py",
                name="trajectory_planner_node",
                output="screen",
                parameters=[str(controller_config_path), str(planner_config_path)],
            ),
        ]
    )
