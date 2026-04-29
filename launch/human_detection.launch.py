"""Launch human_detection node with config."""
from launch import LaunchDescription
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    params_file = PathJoinSubstitution(
        [FindPackageShare("human_detection"), "config", "human_detection.yaml"]
    )
    return LaunchDescription(
        [
            Node(
                package="human_detection",
                executable="human_detection_node",
                name="human_detection_node",
                output="screen",
                parameters=[params_file],
            )
        ]
    )
