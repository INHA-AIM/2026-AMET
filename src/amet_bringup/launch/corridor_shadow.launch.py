"""Launch only the race-branch road-corridor shadow controller."""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    parameters = PathJoinSubstitution(
        [FindPackageShare("amet_bringup"), "config", "corridor_control.yaml"]
    )
    return LaunchDescription(
        [
            Node(
                package="amet_planning_control",
                executable="corridor_shadow_node",
                name="amet_corridor_control_shadow",
                output="screen",
                parameters=[parameters],
            )
        ]
    )
