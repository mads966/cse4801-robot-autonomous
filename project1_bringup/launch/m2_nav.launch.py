#!/usr/bin/env python3
"""Milestone 2 Tasks 2 + 3, one command: AMCL from a wrong initial pose, then goal-to-goal autonomy.

Starts Gazebo + robot (robot at its spawn pose), the ground truth (/truth), Nav2 (nav2_bringup
bringup_launch.py) on maps/world_map.yaml with config/nav2.yaml (Nav2 defaults), RViz
(config/m2.rviz), the pose logger (logs/amcl_run.csv), set_initial_pose (truth + (0.5 m, -0.35 m,
0.35 rad), covariance 0.25/0.25/0.12) and nav_goals (logs/goals.csv). Watch the terminal: it tells
you when to take the three particle-cloud screenshots.

Run (from /ws/project, after Task 1 has saved the map):
  ros2 launch project1_bringup m2_nav.launch.py [out_dir:=/ws/project/m2] [run_goals:=true]
Optional Task 4, in a second terminal after the goals are done:
  ros2 run project1_bringup replan_test --ros-args -p use_sim_time:=true
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('project1_bringup')
    nav_pkg = get_package_share_directory('nav2_bringup')
    out = LaunchConfiguration('out_dir')
    sub = lambda rel: PythonExpression(["'", out, "' + '/", rel, "'"])
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
                                   launch_arguments={'rviz': 'false'}.items())
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_pkg, 'launch', 'bringup_launch.py')),
        launch_arguments={'map': sub('maps/world_map.yaml'),
                          'params_file': os.path.join(pkg, 'config', 'nav2.yaml'),
                          'use_sim_time': 'True'}.items())
    st = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('out_dir', default_value='/ws/project/m2'),
        DeclareLaunchArgument('world_name', default_value='room'),
        DeclareLaunchArgument('run_goals', default_value='true'),
        sim,
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='truth_bridge', output='log',
             arguments=[PythonExpression(["'/world/' + '", LaunchConfiguration('world_name'),
                                          "' + '/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'"])]),
        Node(package='project1_bringup', executable='truth_pose', output='log',
             parameters=[st, {'world': LaunchConfiguration('world_name')}]),
        Node(package='rviz2', executable='rviz2', output='log', parameters=[st],
             arguments=['-d', os.path.join(pkg, 'config', 'm2.rviz')]),
        TimerAction(period=5.0, actions=[nav]),
        TimerAction(period=6.0, actions=[
            Node(package='project1_bringup', executable='set_initial_pose', output='screen',
                 parameters=[st, {'record': sub('logs/initial_pose.txt')}]),
            Node(package='project1_bringup', executable='pose_logger', output='screen',
                 parameters=[st, {'out': sub('logs/amcl_run.csv')}]),
            Node(package='project1_bringup', executable='nav_goals', output='screen',
                 parameters=[st, {'out': sub('logs/goals.csv')}],
                 condition=IfCondition(LaunchConfiguration('run_goals'))),
        ]),
    ])
