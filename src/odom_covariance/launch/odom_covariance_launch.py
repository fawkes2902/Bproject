from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='odom_covatiance',
            executable='odom_covariance_node',
            name='odom_covariance_node',
            output='screen',
            remappings=[
                ('/odom_controller', '/odom_controller'), 
                ('/cmd_vel', '/cmd_vel')  
            ]
        )
    ])
