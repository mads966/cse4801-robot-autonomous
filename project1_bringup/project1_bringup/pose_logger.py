#!/usr/bin/env python3
"""Milestone 2 pose logger: one CSV row every 0.2 s (sim time) with the true pose, the odometry
pose and the map pose (SLAM in Task 1, AMCL in Task 2):

    t,tx,ty,tyaw,ox,oy,oyaw,sx,sy,syaw
    t* = /truth   o* = odom -> base_footprint   s* = map -> base_footprint
    (an empty field = transform not available yet)

It also watches the map -> odom correction C_k. When it changes by more than 2 cm or 1 deg between
two rows, that is a jump (a loop-closure candidate). Jumps are printed and written to a second CSV:

    t,cx,cy,cyaw,dpos,dyaw_deg,tx,ty

Run:  ros2 run project1_bringup pose_logger --ros-args -p use_sim_time:=true \
        -p out:=/ws/project/m2/logs/slam_run.csv -p jumps_out:=/ws/project/m2/logs/slam_jumps.csv
"""
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def fmt(v):
    return '' if v is None else f'{v:.4f}'


class PoseLogger(Node):
    def __init__(self):
        super().__init__('pose_logger')
        self.out = self.declare_parameter('out', '/ws/project/m2/logs/run.csv').value
        self.jumps_out = self.declare_parameter('jumps_out', '').value
        period = self.declare_parameter('period', 0.2).value
        self.base = self.declare_parameter('base_frame', 'base_footprint').value
        os.makedirs(os.path.dirname(self.out), exist_ok=True)
        self.f = open(self.out, 'w', buffering=1)
        self.f.write('t,tx,ty,tyaw,ox,oy,oyaw,sx,sy,syaw\n')
        self.j = None
        if self.jumps_out:
            os.makedirs(os.path.dirname(self.jumps_out), exist_ok=True)
            self.j = open(self.jumps_out, 'w', buffering=1)
            self.j.write('t,cx,cy,cyaw,dpos,dyaw_deg,tx,ty\n')
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.truth, self.prev_c, self.rows = None, None, 0
        self.create_subscription(Odometry, '/truth', self.on_truth, 10)
        self.create_timer(period, self.tick)
        self.get_logger().info(f'logging to {self.out}')

    def on_truth(self, m):
        p = m.pose.pose
        self.truth = (p.position.x, p.position.y, yaw_of(p.orientation))

    def lookup(self, parent, child):
        try:
            t = self.tf.lookup_transform(parent, child, Time())
        except Exception:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0:                               # no /clock yet
            return
        o = self.lookup('odom', self.base)
        s = self.lookup('map', self.base)
        tr = self.truth
        cells = [f'{now:.3f}']
        for p in (tr, o, s):
            cells += [fmt(None if p is None else p[i]) for i in range(3)]
        self.f.write(','.join(cells) + '\n')
        self.rows += 1
        if self.rows % 50 == 0:
            self.get_logger().info(f'{self.rows} rows written')
        c = self.lookup('map', 'odom')
        if c is not None:
            if self.prev_c is not None:
                dpos = math.hypot(c[0] - self.prev_c[0], c[1] - self.prev_c[1])
                dyaw = abs(math.degrees(wrap(c[2] - self.prev_c[2])))
                if dpos > 0.02 or dyaw > 1.0:
                    tx, ty = (tr[0], tr[1]) if tr else (float('nan'), float('nan'))
                    self.get_logger().info(f'map->odom jump at t={now:.1f} s: {dpos * 100:.1f} cm, '
                                           f'{dyaw:.2f} deg (robot at {tx:+.2f}, {ty:+.2f})')
                    if self.j:
                        self.j.write(f'{now:.3f},{c[0]:.4f},{c[1]:.4f},{c[2]:.4f},'
                                     f'{dpos:.4f},{dyaw:.3f},{tx:.3f},{ty:.3f}\n')
            self.prev_c = c


def main():
    rclpy.init()
    n = PoseLogger()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.f.close()
    if n.j:
        n.j.close()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
