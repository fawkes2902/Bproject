import os

from ament_index_python.packages import get_package_share_directory


from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart

from launch_ros.actions import Node

from launch.actions import ExecuteProcess



def generate_launch_description():

    package_name='ugv24' 

    rsp = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory(package_name),'launch','rsp.launch.py'
                )]), launch_arguments={'use_sim_time': 'false', 'use_ros2_control': 'true'}.items()
    )

    # joystick = IncludeLaunchDescription(
    #             PythonLaunchDescriptionSource([os.path.join(
    #                 get_package_share_directory(package_name),'launch','joystick.launch.py'
    #             )])
    # )


    twist_mux_params = os.path.join(get_package_share_directory(package_name),'config','twist_mux.yaml')
    twist_mux = Node(
            package="twist_mux",
            executable="twist_mux",
            parameters=[twist_mux_params],
            remappings=[('/cmd_vel_out','/ackermann_cont/cmd_vel_unstamped')]
        )

    robot_description = Command(['ros2 param get --hide-type /robot_state_publisher robot_description'])

    controller_params_file = os.path.join(get_package_share_directory(package_name),'config','ugv24_controllers.yaml')

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[{'robot_description': robot_description},
                    controller_params_file],
        remappings=[('/ackermann_cont/tf_odometry', '/tf'), ('/ackermann_cont/odometry', '/odom_controller'),    # Remap thanh /odom neu khong dung robot_localization
                    ('/ackermann_cont/reference_unstamped', '/cmd_vel')]    # remap vi topic mac dinh xuat ra cua controller co ten khac
    )

    delayed_controller_manager = TimerAction(period=3.0, actions=[controller_manager])

    ackermann_drive_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["ackermann_cont"],
    )

    delayed_ackermann_drive_spawner = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=controller_manager,
            on_start=[ackermann_drive_spawner],
        )
    )

    joint_broad_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_broad"],
    )

    delayed_joint_broad_spawner = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=controller_manager,
            on_start=[joint_broad_spawner],
        )
    )

    lidar_launch_file = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory(package_name),'launch','rplidar.launch.py'
                )]), 
    )

    delayed_lidar = TimerAction(period=5.0, actions=[lidar_launch_file])

    odom_covariance_launch = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory('odom_covariance'),'launch','odom_covariance_launch.py'
                )]), 
    )

    delayed_odom_covariance = TimerAction(period=6.0, actions=[odom_covariance_launch])

    laser_localization_file = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory(package_name),'launch','laser_localization_launch.py'
                )]), 
    )

    delayed_laser_localization = TimerAction(period=7.0, actions=[laser_localization_file])

    localization_launch_file = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory(package_name),'launch','localization_launch.py'
                )]), 
    ) 

    delayed_localization = TimerAction(period=8.0, actions=[localization_launch_file])

    data_exporter_launch = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('data_exporter'),
                        'launch',
                        'data_exporter_launch.py'
                    )
                )
    )

    rosbag_record = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'record',
            '/odom',
            '/odom_noisy',
            '/imu_raw_data',
            '/imu_noise_reduction',
            '--output', 'ugv24_bag'
        ],
        output='screen'
    )

    return LaunchDescription([
        rsp,
        # joystick,
        # twist_mux,
        delayed_controller_manager,
        delayed_ackermann_drive_spawner,
        delayed_joint_broad_spawner,
        delayed_lidar,
        # delayed_laser_localization,
        delayed_odom_covariance,
        delayed_localization,
        # data_exporter_launch,
        # rosbag_record,
    ])