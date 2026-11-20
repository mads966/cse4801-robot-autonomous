#!/usr/bin/env bash
# Milestone 2, Task 1 rubric item "map and pose graph saved and reloadable" (Lab 20, Part A).
# Starts a fresh simulation, reloads the serialized pose graph m2/maps/world_pg in slam_toolbox
# LOCALIZATION mode (map_start_pose = spawn pose 0 0 0), and checks that slam_toolbox publishes the
# reloaded /map and a map -> base_footprint pose that agrees with /truth. Writes
# m2/logs/posegraph_reload_check.txt. Run inside the container, with nothing else running:
#   /ws/project/tools/posegraph_reload_check.sh [/ws/project/m2]
set -u
M2=${1:-/ws/project/m2}
OUT=$M2/logs/posegraph_reload_check.txt
PARAMS=/tmp/slam_reload.yaml
cat > $PARAMS <<EOF
slam_toolbox:
  ros__parameters:
    mode: localization
    odom_frame: odom
    map_frame: map
    base_frame: base_footprint
    scan_topic: /scan
    resolution: 0.05
    max_laser_range: 8.0
    map_update_interval: 2.0
    map_file_name: $M2/maps/world_pg
    map_start_pose: [0.0, 0.0, 0.0]
EOF
echo "starting simulation ..."
ros2 launch project1_bringup sim.launch.py rviz:=false > /tmp/reload_sim.log 2>&1 &
sleep 15
ros2 run ros_gz_bridge parameter_bridge '/world/room/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' >/dev/null 2>&1 &
ros2 run project1_bringup truth_pose --ros-args -p use_sim_time:=true >/dev/null 2>&1 &
echo "reloading the pose graph $M2/maps/world_pg in slam_toolbox localization mode ..."
ros2 launch slam_toolbox localization_launch.py slam_params_file:=$PARAMS use_sim_time:=true > /tmp/reload_slam.log 2>&1 &
sleep 20
cat > /tmp/reload_check.py <<'PYEOF'
import math, sys, time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid, Odometry
from tf2_ros import Buffer, TransformListener
rclpy.init()
n = Node('reload_check', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
st = {'map': None, 'truth': None}
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid, '/map', lambda m: st.__setitem__('map', m), qos)
n.create_subscription(Odometry, '/truth', lambda m: st.__setitem__('truth', m.pose.pose.position), 10)
buf = Buffer(); TransformListener(buf, n)
end = time.time() + 10
pose = None
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
    try:
        t = buf.lookup_transform('map', 'base_footprint', Time()).transform.translation
        pose = (t.x, t.y)
    except Exception:
        pass
lines = ['Pose-graph reload check (slam_toolbox localization mode, map_start_pose = [0, 0, 0])',
         f'pose graph file: {sys.argv[1]}/maps/world_pg.posegraph + .data']
m = st['map']
lines.append(f'/map received: {"YES" if m else "NO"}' + (f', {m.info.width} x {m.info.height} cells at {m.info.resolution:.3f} m, '
             f'{sum(1 for v in m.data if v == 100)} occupied cells' if m else ''))
tr = st['truth']
if pose and tr:
    e = math.hypot(pose[0] - tr.x, pose[1] - tr.y)
    lines.append(f'map -> base_footprint: ({pose[0]:+.3f}, {pose[1]:+.3f});  /truth: ({tr.x:+.3f}, {tr.y:+.3f});  error {e * 100:.1f} cm')
    ok = m is not None and e < 0.15
else:
    lines.append(f'map -> base_footprint available: {"YES" if pose else "NO"}; /truth available: {"YES" if tr else "NO"}')
    ok = False
lines.append(f'RESULT: {"RELOADABLE - the saved pose graph was loaded and the robot localized in it" if ok else "CHECK FAILED"}')
txt = '\n'.join(lines) + '\n'
print(txt)
open(sys.argv[2], 'w').write(txt)
PYEOF
python3 /tmp/reload_check.py "$M2" "$OUT"
echo "slam_toolbox log lines about the reload:"
grep -iE 'deserializ|loading|localization|pose graph|error' /tmp/reload_slam.log | head -8 | tee -a "$OUT"
/ws/project/tools/stop_all.sh
