#!/usr/bin/env python3
"""Bring up the project1_bot robot in a Gazebo Harmonic world with the ros_gz bridge,
robot_state_publisher and RViz (Milestone 1; reused by the Milestone 2 launch files).

Run:  ros2 launch project1_bringup sim.launch.py
      ros2 launch project1_bringup sim.launch.py world:=room_m1.sdf      (the Milestone 1 room)
      ros2 launch project1_bringup sim.launch.py rviz:=false
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('project1_bringup')
    xacro = os.path.join(pkg, 'urdf', 'robot.urdf.xacro')
    bridge = os.path.join(pkg, 'config', 'bridge.yaml')
    robot_desc = ParameterValue(Command(['xacro ', xacro]), value_type=str)
    world = PathJoinSubstitution([pkg, 'worlds', LaunchConfiguration('world')])
    rviz_cfg = PathJoinSubstitution([pkg, 'config', LaunchConfiguration('rviz_config')])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('world', default_value='room.sdf'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value='robot.rviz'),
        # Gazebo Harmonic
        ExecuteProcess(cmd=['gz', 'sim', '-r', world], output='screen'),
        # Publish URDF -> tf + /robot_description
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
             output='screen'),
        # Spawn the robot at the world origin, facing +x
        Node(package='ros_gz_sim', executable='create',
             arguments=['-name', 'project1_bot', '-topic', 'robot_description',
                        '-x', '0', '-y', '0', '-z', '0.05'], output='screen'),
        # Bridge Gazebo <-> ROS 2
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['--ros-args', '-p', f'config_file:={bridge}'], output='screen'),
        # Gazebo stamps /scan with its own frame name for the LiDAR,
        # <model>/<link>/<sensor> = project1_bot/base_footprint/lidar (fixed joints are merged
        # into base_footprint). Tie it to the URDF's laser frame, so /scan has a tf path
        # (Labs 17-22 did the same for air_bot).
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'laser',
                        '--child-frame-id', 'project1_bot/base_footprint/lidar'],
             parameters=[{'use_sim_time': True}], output='log'),
        # Visualization
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             parameters=[{'use_sim_time': True}], output='log',
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
