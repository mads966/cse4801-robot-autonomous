#!/usr/bin/env bash
# Stop everything a Milestone 2 run may have left behind (run it inside the container
# before starting the next launch, if Ctrl-C did not close Gazebo or Nav2 cleanly).
pkill -f 'gz sim' ; pkill -f 'ruby.*gz' ; pkill -f parameter_bridge
pkill -f 'slam_toolbox|nav2_|amcl|map_server|lifecycle_manager|opennav|component_container'
pkill -f 'project1_bringup/(truth_pose|pose_logger|tour|set_initial_pose|nav_goals|replan_test)'
pkill -f 'rviz2|robot_state_publisher|static_transform_publisher'
sleep 2
ros2 daemon stop >/dev/null 2>&1
echo "stopped"
