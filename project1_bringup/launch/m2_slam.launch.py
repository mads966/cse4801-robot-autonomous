#!/usr/bin/env python3
"""Milestone 2 Task 1, one command: map the world with slam_toolbox while the robot drives a loop.

Starts Gazebo + robot (sim.launch.py), the ground truth (/truth), slam_toolbox with config/slam.yaml,
RViz (config/m2.rviz), the pose logger (logs/slam_run.csv + logs/slam_jumps.csv) and, after a few
seconds, the tour. When the tour is done it saves maps/world_map.{pgm,yaml} and the pose graph
maps/world_pg.{posegraph,data}; then stop everything with Ctrl-C.

Run (from /ws/project, after colcon build and source install/setup.bash):
  ros2 launch project1_bringup m2_slam.launch.py [out_dir:=/ws/project/m2]
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('project1_bringup')
    slam_pkg = get_package_share_directory('slam_toolbox')
    out = LaunchConfiguration('out_dir')
    sub = lambda rel: PythonExpression(["'", out, "' + '/", rel, "'"])
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
                                   launch_arguments={'rviz': 'false'}.items())
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': os.path.join(pkg, 'config', 'slam.yaml'),
                          'use_sim_time': 'true'}.items())
    st = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('out_dir', default_value='/ws/project/m2'),
        DeclareLaunchArgument('world_name', default_value='room'),
        sim,
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='truth_bridge', output='log',
             arguments=[PythonExpression(["'/world/' + '", LaunchConfiguration('world_name'),
                                          "' + '/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'"])]),
        Node(package='project1_bringup', executable='truth_pose', output='log',
             parameters=[st, {'world': LaunchConfiguration('world_name')}]),
        Node(package='rviz2', executable='rviz2', output='log', parameters=[st],
             arguments=['-d', os.path.join(pkg, 'config', 'm2.rviz')]),
        TimerAction(period=5.0, actions=[slam]),
        TimerAction(period=8.0, actions=[
            Node(package='project1_bringup', executable='pose_logger', output='screen',
                 parameters=[st, {'out': sub('logs/slam_run.csv'), 'jumps_out': sub('logs/slam_jumps.csv')}])]),
        TimerAction(period=12.0, actions=[
            Node(package='project1_bringup', executable='tour', output='screen',
                 parameters=[st, {'save_prefix': sub('maps/world_map'), 'graph_prefix': sub('maps/world_pg')}])]),
    ])
