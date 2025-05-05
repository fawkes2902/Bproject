import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
# from launch.substitutions import Command
# from launch.actions import RegisterEventHandler
# from launch.event_handlers import OnProcessStart

from launch_ros.actions import Node

def generate_launch_description():

    package_name='ugv24'

    static_transform_publisher = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["--x", "0", "--y", "0","--z", "0",
                   "--qx", "0", "--qy", "0", "--qz", "0", "--qw", "1",
                   "--frame-id", "base_link",
                   "--child-frame-id", "imu_link"],
    )

    imu_driver = Node(
        package="ugv24_firmware",
        executable="read_mpu6050.py",
    )

    ekf_IMU_encoder_params_file = os.path.join(get_package_share_directory(package_name),'config','ekf_IMU_encoder.yaml')

    robot_localization_IMU_encoder = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_IMU_encoder_node",
        output="screen",
        parameters=[ekf_IMU_encoder_params_file],
        remappings=[('/odometry/filtered', '/odom_IMU_encoder')],    
    )

    robot_localization_params_file = os.path.join(get_package_share_directory(package_name),'config','ekf_combine_all.yaml')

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

    imu_madgwick_filter_node = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory('imu_filter_madgwick'),'launch','imu_filter.launch.py'
                )]), 
    )

    return LaunchDescription([
        static_transform_publisher,
        imu_driver,
        robot_localization_IMU_encoder,
        robot_localization,
        imu_republisher_cpp,
        # imu_madgwick_filter_node,   
    ])