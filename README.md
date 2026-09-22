# CSE4801 Robotics Autonomy Semester Project

## Milestone 1 - Robot & World

ROS 2 Jazzy / Gazebo Harmonic implementation for Milestone 1.

### Team
- Neva Ildem
- Madison Sujanani
- Ivan Marriott

## Package
`project1_bringup`

## How to Build
cd /ws
colcon build --symlink-install
source install/setup.bash

## How to Launch
ros2 launch project1_bringup sim.launch.py

## Verify Topics
ros2 topic list
ros2 topic echo /scan
ros2 topic echo /odom
ros2 topic echo /joint_states

## Teleop
ros2 run teleop_twist_keyboard teleop_twist_keyboard

## TF Verification
ros2 run tf2_tools view_frames

# Milestone 1 Requirements
- Differential-drive robot modeled in URDF/Xacro
- 2-D LiDAR
- Gazebo Harmonic world
- /scan, /odom, and /joint_states
- Correct TF tree
- Teleoperation
- One-command bring-up
