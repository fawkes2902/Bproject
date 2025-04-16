import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    package_name='ugv24'

    laser_localization_config = os.path.join(get_package_share_directory(package_name),'config','lidar_to_odom.yaml')

    laser_localization_node = Node(
        package="ros2_laser_scan_matcher",
        executable="laser_scan_matcher",
        name="laser_scan_matcher_node",
        output="screen",
        parameters=[laser_localization_config],
    )

    laser_republisher_pose = Node(
        package="ugv24_laser_republisher",
        executable="laser_scan_matcher_republisher",
    )

    return LaunchDescription([
        laser_localization_node,
        # laser_republisher_pose,
    ])
