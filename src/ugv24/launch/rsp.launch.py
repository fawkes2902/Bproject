import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, Command
from launch.actions import DeclareLaunchArgument, ExecuteProcess 
from launch_ros.actions import Node

import xacro


def generate_launch_description():

    # Check if we're told to use sim time
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_ros2_control = LaunchConfiguration('use_ros2_control')

    # Process the URDF file
    robot_pkg_path = os.path.join(get_package_share_directory('ugv24'))
    xacro_file = os.path.join(robot_pkg_path,'description','ugv24.urdf.xacro')
    e_acker_params_file = os.path.join(robot_pkg_path, 'config', 'e_ackermann_params.yaml')
    
    # Import filter node
    filter_path = os.path.join(robot_pkg_path,'sp_nodes','tf_filter.py')

    # robot_description_config = xacro.process_file(xacro_file).toxml()
    robot_description_config = Command(['xacro ', xacro_file, ' use_ros2_control:=', use_ros2_control, ' sim_mode:=', use_sim_time])
    
    # Create a robot_state_publisher node
    params = {'robot_description': robot_description_config, 'use_sim_time': use_sim_time}
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher', 
        output='screen',
        parameters=[params]
    )

    # Add E_Ackermann_Node
    node_e_ackermann = Node(
    package='electronic_ackermann_steering_controller',  
    executable='e_ackermann_node',                      
    name='e_ackermann_node',                            
    output='screen',
    parameters=[e_acker_params_file]
)

    # Launch!
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use sim time if true'),
        
        DeclareLaunchArgument(
            'use_ros2_control',
            default_value='true',
            description='Use ros2_control if true'),
        
        node_robot_state_publisher
        # node_e_ackermann               
        
        # ExecuteProcess(
        #     cmd=['python3', filter_path],
        #     output='screen'
        # ),

        # ExecuteProcess(
        #     cmd=['ros2', 'bag', 'record', '/export_tf', '-o', 'export_tf_bag'],
        #     output='screen'
        # )

    ])
