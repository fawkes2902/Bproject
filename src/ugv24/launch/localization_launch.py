import os

from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
# from launch.actions import DeclareLaunchArgument
# from launch.substitutions import LaunchConfiguration
# from launch.conditions import UnlessCondition, IfCondition

def generate_launch_description():

    package_name='ugv24'

    static_transform_publisher = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["--x", "0", "--y", "0","--z", "-60",
                   "--qx", "0", "--qy", "0", "--qz", "0", "--qw", "1",
                   "--frame-id", "base_link",
                   "--child-frame-id", "imu_link"],
    )

    imu_driver = Node(
        package="ugv24_firmware",
        executable="read_mpu6050.py",
    )

    robot_localization_params_file = os.path.join(get_package_share_directory(package_name),'config','ekf.yaml')

    robot_localization = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[robot_localization_params_file],
        remappings=[('/odometry/filtered', '/odom')],    # remap vi cac thanh phan khac su dung /odom
    )

    imu_republisher_cpp = Node(
        package="ugv24_imu_republisher",
        executable="imu_republisher",
    )

    return LaunchDescription([
        static_transform_publisher,
        imu_driver,
        robot_localization,
        imu_republisher_cpp,   
    ])