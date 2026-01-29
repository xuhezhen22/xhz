#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Get the package directory
    pkg_share = get_package_share_directory('arms_gen2')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')
    
    # Path to xacro file
    xacro_file = os.path.join(pkg_share, 'urdf', 'arms_gen2_urdf.xacro')
    
    # Path to controller config
    controller_config_file = os.path.join(pkg_share, 'config', 'controller_config.yaml')
    
    # Declare launch arguments
    declare_paused_arg = DeclareLaunchArgument(
        'paused',
        default_value='false',
        description='Start Gazebo paused'
    )
    
    declare_use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    declare_gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Start Gazebo GUI'
    )
    
    declare_headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run Gazebo in headless mode'
    )
    
    declare_debug_arg = DeclareLaunchArgument(
        'debug',
        default_value='false',
        description='Enable debug mode'
    )
    
    # Process xacro file to get robot description
    robot_description_content = Command([
        'xacro ', xacro_file
    ])
    
    # Robot State Publisher node
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_content,
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }]
    )
    
    # Include Gazebo launch file
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'pause': LaunchConfiguration('paused'),
            'gui': LaunchConfiguration('gui'),
            'verbose': 'true'
        }.items()
    )
    
    # Spawn robot in Gazebo
    spawn_entity_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_model',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'arms_gen2',
            '-z', '0.1'
        ]
    )
    
    return LaunchDescription([
        declare_paused_arg,
        declare_use_sim_time_arg,
        declare_gui_arg,
        declare_headless_arg,
        declare_debug_arg,
        gazebo_launch,
        robot_state_publisher_node,
        spawn_entity_node
    ])

