tidy() { sed -u 's/^\[INFO\] \[[0-9.]*\] \[[a-z_]*\]: //'; }   # shorten ROS log lines

start_truth() {           # ground truth: bridge Gazebo's poses, republish air_bot's as /truth
  pgrep -f truth_pose.py >/dev/null && return
  ros2 run ros_gz_bridge parameter_bridge \
    '/world/room/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' >/dev/null 2>&1 &
  python3 truth_pose.py --ros-args -p use_sim_time:=true >/dev/null 2>&1 &
  sleep 2
}

stop_nav() { pkill -f 'nav2_bringup|nav2_|amcl|map_server|lifecycle_manager|opennav'; sleep 2; }

start_nav() {             # Nav2 + AMCL on room_map.yaml, robot at (x, y, yaw); usage: start_nav [x y yaw]
  pgrep -f static_transform_publisher >/dev/null ||    # /scan's frame is Gazebo's name for 'laser'
    ros2 run tf2_ros static_transform_publisher --frame-id laser \
      --child-frame-id air_bot/base_footprint/lidar >/dev/null 2>&1 &
  for try in 1 2 3; do      # Nav2's lifecycle start-up sometimes stalls; if so, start it again
    ros2 launch nav2_bringup bringup_launch.py map:="$PWD/room_map.yaml" \
      params_file:="$PWD/nav2.yaml" use_sim_time:=True >/tmp/nav.log 2>&1 &
    for i in $(seq 40); do  # AMCL publishes map -> odom only once it has an initial pose,
      ros2 lifecycle get /amcl 2>/dev/null | grep -q '^active' && break   # and the rest of
      sleep 1               # Nav2 waits for that transform before it activates
    done
    set_pose ${1:-0.0} ${2:-0.0} ${3:-0.0}
    for i in $(seq 40); do
      ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q '^active' && break
      sleep 1
    done
    ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q '^active' && break
    echo "Nav2 did not start (see /tmp/nav.log); trying again"
    stop_nav
  done
  echo "Nav2 active"
}

set_pose() {              # tell AMCL where the robot is, as RViz's 2D Pose Estimate; usage: set_pose x y yaw
  ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
    "{header: {frame_id: map}, pose: {pose: {position: {x: $1, y: $2},
      orientation: {z: $(python3 -c "import math; print(math.sin($3/2))"), w: $(python3 -c "import math; print(math.cos($3/2))")}},
      covariance: [0.06,0,0,0,0,0, 0,0.06,0,0,0,0, 0,0,0,0,0,0,
                   0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.06]}}" >/dev/null
  sleep 2
}

drop_box() {              # a 0.4 m box that is not on the map; usage: drop_box name x y
  local sdf="<sdf version='1.9'><model name='$1'><static>true</static><pose>$2 $3 0.2 0 0 0</pose>"
  sdf+="<link name='l'><collision name='c'><geometry><box><size>0.4 0.4 0.4</size></box></geometry></collision>"
  sdf+="<visual name='v'><geometry><box><size>0.4 0.4 0.4</size></box></geometry></visual></link></model></sdf>"
  gz service -s /world/room/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
    --timeout 3000 --req "sdf: \"$sdf\""
}

stop_all() {              # stop every node these helpers started; run it before restarting the simulation
  ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}' >/dev/null 2>&1
  pkill -f 'python3 .*[.]py --ros-args'               # truth_pose.py and the lab's own nodes
  pkill -f 'dynamic_pose/info@'                       # the ground-truth bridge
  pkill -f 'ekf_node|slam_toolbox|nav2_|amcl|map_server|lifecycle_manager|opennav|static_transform_publisher'
  sleep 2
  ros2 daemon stop >/dev/null 2>&1                    # so that ros2 node list forgets the stopped nodes
}
