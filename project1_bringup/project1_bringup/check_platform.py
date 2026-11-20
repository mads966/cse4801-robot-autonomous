#!/usr/bin/env python3
"""Milestone 2 Step 0: check the bring-up before mapping.

Listens for 5 s and checks:
  * /scan, /odom, /joint_states, /truth arrive (and at what rate);
  * the /scan frame has a tf path to base_footprint, and odom -> base_footprint exists;
  * the LiDAR is level: at the spawn pose (0, 0, facing +x) in the M2 world, the walls behind
    and to the right are 1.45 m away; ahead and left the corridors are longer than the 8 m range.
    A tilted LiDAR hits the floor and reads ~1 m or less ahead.

Run:  ros2 run project1_bringup check_platform --ros-args -p use_sim_time:=true
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import Buffer, TransformListener


class Check(Node):
    def __init__(self):
        super().__init__('check_platform')
        self.count = {'/scan': 0, '/odom': 0, '/joint_states': 0, '/truth': 0}
        self.scan, self.truth = None, None
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', lambda m: self.inc('/odom'), 10)
        self.create_subscription(JointState, '/joint_states', lambda m: self.inc('/joint_states'), 10)
        self.create_subscription(Odometry, '/truth', self.on_truth, 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)

    def inc(self, k):
        self.count[k] += 1

    def on_scan(self, m):
        self.inc('/scan')
        self.scan = m

    def on_truth(self, m):
        self.inc('/truth')
        self.truth = m.pose.pose.position

    def range_at(self, a):
        s = self.scan
        n = len(s.ranges)
        i = int(round((a - s.angle_min) / s.angle_increment)) % n
        vals = [s.ranges[(i + k) % n] for k in (-1, 0, 1)]
        vals = [v for v in vals if math.isfinite(v)]
        return min(vals) if vals else float('inf')

    def tf_ok(self, parent, child):
        try:
            self.tf.lookup_transform(parent, child, Time())
            return True
        except Exception as e:
            return str(e).splitlines()[0]


def main():
    rclpy.init()
    n = Check()
    end = time.time() + 5.0
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
    ok = True
    print('\n=== topics (messages in 5 s) ===')
    for k, v in n.count.items():
        flag = 'OK ' if v > 0 else 'MISSING'
        if v == 0 and k != '/truth':
            ok = False
        print(f'  {flag:7s} {k:14s} {v / 5.0:6.1f} Hz')
    print('=== tf ===')
    if n.scan is not None:
        fid = n.scan.header.frame_id
        r = n.tf_ok('base_footprint', fid)
        print(f'  scan frame_id: {fid}')
        print(f'  base_footprint -> {fid}: {"OK" if r is True else r}')
        ok &= r is True
    r = n.tf_ok('odom', 'base_footprint')
    print(f'  odom -> base_footprint: {"OK" if r is True else r}')
    ok &= r is True
    for c in ('base_link', 'laser', 'left_wheel', 'right_wheel'):
        r = n.tf_ok('base_footprint', c)
        print(f'  base_footprint -> {c}: {"OK" if r is True else r}')
        ok &= r is True
    if n.scan is not None:
        print('=== LiDAR level check (robot at spawn, facing +x) ===')
        ah, le, be, ri = (n.range_at(a) for a in (0.0, math.pi / 2, math.pi, -math.pi / 2))
        print(f'  ahead {ah:5.2f} m   left {le:5.2f} m   behind {be:5.2f} m   right {ri:5.2f} m')
        print('  expected: ahead inf (> 8 m)  left inf (> 8 m)  behind ~1.45 m  right ~1.45 m')
        level = ah > 3.0 and 1.2 < be < 1.7 and 1.2 < ri < 1.7
        print(f'  LiDAR {"LEVEL" if level else "NOT LEVEL / robot not at spawn"}')
        ok &= level
    if n.truth is not None:
        print(f'=== /truth: ({n.truth.x:+.3f}, {n.truth.y:+.3f}) ===')
    print(f'\nRESULT: {"ALL CHECKS PASSED" if ok else "SOME CHECKS FAILED"}\n')
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
