#!/usr/bin/env python3
"""Lab 19: compare the SLAM pose and the odometry pose with the ground truth while the robot drives.

Every second it reads the robot pose two ways from TF -- map -> base_footprint (slam_toolbox) and
odom -> base_footprint (wheel odometry) -- and compares both with /truth. The map and odom frames
start where the robot spawns, at the world origin, so all three should agree. It prints a line
every 10 s, and a summary once the robot has driven and then stood still for 5 s.

Run:  python3 slam_eval.py --ros-args -p use_sim_time:=true
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class SlamEval(Node):
    def __init__(self):
        super().__init__('slam_eval')
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.truth, self.rows, self.moved, self.still, self.prev = None, [], 0.0, 0, None
        self.create_subscription(Odometry, '/truth', self.on_truth, 10)
        self.create_timer(1.0, self.tick)

    def on_truth(self, m):
        p = m.pose.pose
        self.truth = (p.position.x, p.position.y, yaw_of(p.orientation))

    def pose(self, frame):
        try:
            t = self.tf.lookup_transform(frame, 'base_footprint', Time())
        except Exception:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def tick(self):
        s, o = self.pose('map'), self.pose('odom')
        if self.truth is None or s is None or o is None:
            return
        x, y, th = self.truth
        err = lambda p: (math.hypot(p[0] - x, p[1] - y), abs(math.degrees(wrap(p[2] - th))))
        eo, es = err(o), err(s)
        try:
            c = self.tf.lookup_transform('map', 'odom', Time()).transform
            corr = (math.hypot(c.translation.x, c.translation.y), math.degrees(yaw_of(c.rotation)))
        except Exception:
            corr = (0.0, 0.0)
        self.rows.append((eo, es))
        if self.prev is not None:
            step = math.hypot(x - self.prev[0], y - self.prev[1])
            self.moved += step
            self.still = self.still + 1 if step < 0.005 else 0
        self.prev = (x, y)
        n = len(self.rows)
        if n == 1:
            print('   t    truth (x, y)       odometry error       SLAM error        map->odom correction',
                  flush=True)
        if n % 10 == 1:
            print(f'{n - 1:4d} s  ({x:+5.2f}, {y:+5.2f})   {eo[0] * 100:5.1f} cm {eo[1]:5.1f} deg   '
                  f'{es[0] * 100:4.1f} cm {es[1]:4.1f} deg     {corr[0] * 100:5.1f} cm {corr[1]:+6.1f} deg', flush=True)
        if self.moved > 1.0 and self.still >= 5:
            mo = [r[0] for r in self.rows]
            ms = [r[1] for r in self.rows]
            print(f'over {n} s and {self.moved:.1f} m:', flush=True)
            for name, r in (('odometry', mo), ('SLAM', ms)):
                print(f'  {name:9s} position error mean {sum(e[0] for e in r) / n * 100:5.1f} cm, '
                      f'max {max(e[0] for e in r) * 100:5.1f} cm;  heading error mean '
                      f'{sum(e[1] for e in r) / n:4.1f} deg, max {max(e[1] for e in r):4.1f} deg', flush=True)
            raise SystemExit


def main():
    rclpy.init()
    node = SlamEval()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
