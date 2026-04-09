from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def resolve_package_root() -> Path:
    package_name = "px4nmpc"
    launch_file = Path(__file__).resolve()

    for ancestor in launch_file.parents:
        if (ancestor / "package.xml").exists() and (ancestor / "config").exists():
            return ancestor

        source_root = ancestor / "src" / package_name
        if (source_root / "package.xml").exists() and (source_root / "config").exists():
            return source_root

    return launch_file.parents[1]


def resolve_config_path(filename: str) -> Path:
    return resolve_package_root() / "config" / filename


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
