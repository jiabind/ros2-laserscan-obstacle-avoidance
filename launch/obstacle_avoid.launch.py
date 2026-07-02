import os

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    package_share = get_package_share_directory(
        "my_first_ros2_pkg"
    )

    config_file = os.path.join(
        package_share,
        "config",
        "obstacle_avoid.yaml"
    )

    obstacle_avoid_node = Node(
        package="my_first_ros2_pkg",
        executable="my_obstacle_avoid_v2",
        name="obstacle_avoid",
        output="screen",
        parameters=[config_file]
    )

    return LaunchDescription([
        obstacle_avoid_node
    ])
