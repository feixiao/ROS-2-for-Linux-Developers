#!/usr/bin/env python3
"""
Gazebo Simulation Demo Launch File
Starts Gazebo server and client, spawns robot, opens RVL visualization.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Get the launch directory
    package_dir = get_package_share_directory('gazebo_simulation_demo')

    # Launch configuration variables
    use_sim_time = LaunchConfiguration('use_sim_time')
    xacro_file = os.path.join(package_dir, 'config', 'robot.urdf.xacro')

    # Declare launch arguments
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock'
    )

    # Start Gazebo Server
    gazebo_server = ExecuteProcess(
        cmd=['gazebo', '--verbose', '-s', 'libgazebo_ros_init.so',
             '-s', 'libgazebo_ros_factory.so'],
        output='screen'
    )

    # Start Gazebo Client (wait for server)
    gazebo_client = ExecuteProcess(
        cmd=['gz', 'topic', 'list'],
        output='screen'
    )

    # Spawn robot
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'gazebo_sim',
            '-file', xacro_file
        ],
        output='screen'
    )

    # Robot state publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        arguments=[xacro_file],
        output='screen'
    )

    # Joint state publisher
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        output='screen'
    )

    return LaunchDescription([
        declare_use_sim_time,
        gazebo_server,
        gazebo_client,
        spawn_robot,
        robot_state_publisher,
        joint_state_publisher
    ])