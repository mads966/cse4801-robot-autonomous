#!/usr/bin/env python3
"""Bring up the project1_bot robot in a Gazebo Harmonic world with the ros_gz bridge,
robot_state_publisher and RViz. Reused by every lab from L08 on.

Run:  ros2 launch project1_bringup sim.launch.py
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('project1_bringup')
    xacro = os.path.join(pkg, 'urdf', 'robot.urdf.xacro')
    world = os.path.join(pkg, 'worlds', 'room.sdf')
    bridge = os.path.join(pkg, 'config', 'bridge.yaml')
    rviz = os.path.join(pkg, 'config', 'robot.rviz')
    robot_desc = ParameterValue(Command(['xacro ', xacro]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        # Gazebo Harmonic
        ExecuteProcess(cmd=['gz', 'sim', '-r', world], output='screen'),
        # Publish URDF -> tf + /robot_description
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
             output='screen'),
        # Spawn the robot into Gazebo from /robot_description
        Node(package='ros_gz_sim', executable='create',
             arguments=['-name', 'project1_bot', '-topic', 'robot_description',
                        '-z', '0.1'], output='screen'),
        # Bridge Gazebo <-> ROS 2
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['--ros-args', '-p', f'config_file:={bridge}'], output='screen'),
        # Visualization
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz],
             parameters=[{'use_sim_time': True}], output='screen'),
    ])
