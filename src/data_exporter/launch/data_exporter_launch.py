import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='data_exporter',
            executable='data_exporter_node',
            name='data_exporter',
            output='screen',
            parameters=[],
            remappings=[],
        )
    ])
