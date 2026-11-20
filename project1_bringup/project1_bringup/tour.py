#!/usr/bin/env python3
"""Milestone 2 Task 1: drive the SLAM tour (adapted from Lab 19 tour.py), then save the map.

Default route: once around the inner block along the corridor center lines and back past the
start, (7,0) -> (7,7) -> (0,7) -> (0,0) -> (7,0), about 35 m. The robot spawns at (0,0) facing +x.
The last leg drives through the already-mapped south corridor a second time, so slam_toolbox
can close the loop. It steers by the true pose (/truth), so the route is the same on every run.

When the route is done it stops, waits a few seconds for the last map update, and (if
save_prefix is set) saves the map with map_saver_cli (.pgm + .yaml) and serializes the pose graph
(slam_toolbox serialize_map -> .posegraph + .data).

Run:  ros2 run project1_bringup tour --ros-args -p use_sim_time:=true \
        -p save_prefix:=/ws/project/m2/maps/world_map -p graph_prefix:=/ws/project/m2/maps/world_pg
"""
import math
import os
import subprocess
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

ROUTE = [7.0, 0.0, 7.0, 7.0, 0.0, 7.0, 0.0, 0.0, 7.0, 0.0]


class Tour(Node):
    def __init__(self):
        super().__init__('tour')
        self.v = self.declare_parameter('v', 0.25).value              # cruise speed [m/s]
        r = list(self.declare_parameter('route', ROUTE).value)
        self.wp = [(r[i], r[i + 1]) for i in range(0, len(r) - 1, 2)]
        self.save_prefix = self.declare_parameter('save_prefix', '').value
        self.graph_prefix = self.declare_parameter('graph_prefix', '').value
        self.pose, self.k, self.dist, self.last, self.t0 = None, 0, 0.0, None, None
        self.create_subscription(Odometry, '/truth', self.on_truth, 10)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'route: {self.wp}')

    def on_truth(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def tick(self):
        if self.pose is None or self.get_clock().now().nanoseconds == 0:
            return
        x, y, th = self.pose
        if self.last is None:
            self.t0 = self.get_clock().now()
            self.get_logger().info('tour started')
        else:
            self.dist += math.hypot(x - self.last[0], y - self.last[1])
        self.last = (x, y)
        gx, gy = self.wp[self.k]
        d = math.hypot(gx - x, gy - y)
        bearing = math.atan2(gy - y, gx - x)
        err = math.atan2(math.sin(bearing - th), math.cos(bearing - th))
        cmd = Twist()
        if d < 0.10:                                  # reached: next waypoint
            self.get_logger().info(f'waypoint {self.k + 1}/{len(self.wp)} ({gx:+.1f}, {gy:+.1f}) reached')
            self.k += 1
            if self.k == len(self.wp):
                self.cmd.publish(cmd)
                t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
                self.get_logger().info(f'DONE: {self.dist:.1f} m in {t:.0f} s')
                raise SystemExit
            return
        cmd.angular.z = max(-0.8, min(0.8, 2.0 * err))
        if abs(err) < 0.2:                            # roughly facing it: drive
            cmd.linear.x = min(self.v, 0.5 * d + 0.05)
        self.cmd.publish(cmd)


def run(cmd):
    print('$ ' + ' '.join(cmd), flush=True)
    r = subprocess.run(cmd, capture_output=True, text=True)
    print((r.stdout + r.stderr).strip()[-1500:], flush=True)
    return r.returncode == 0


def main():
    rclpy.init()
    node = Tour()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    except KeyboardInterrupt:
        rclpy.try_shutdown()
        return
    for _ in range(5):                                # make sure the robot is stopped
        node.cmd.publish(Twist())
        time.sleep(0.05)
    save, graph = node.save_prefix, node.graph_prefix
    node.destroy_node()
    rclpy.try_shutdown()
    if save or graph:
        print('waiting 6 s for the last map update ...', flush=True)
        time.sleep(6.0)
    if save:
        os.makedirs(os.path.dirname(save), exist_ok=True)
        ok = run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', save, '--ros-args',
                  '-p', 'use_sim_time:=true', '-p', 'save_map_timeout:=10.0'])
        print(f'MAP SAVE {"OK" if ok else "FAILED"}: {save}.pgm / .yaml', flush=True)
    if graph:
        os.makedirs(os.path.dirname(graph), exist_ok=True)
        ok = run(['ros2', 'service', 'call', '/slam_toolbox/serialize_map',
                  'slam_toolbox/srv/SerializePoseGraph', "{filename: '" + graph + "'}"])
        print(f'POSE GRAPH SAVE {"OK" if ok else "FAILED"}: {graph}.posegraph / .data', flush=True)
    print('TOUR FINISHED. You can stop the launch with Ctrl-C.', flush=True)


if __name__ == '__main__':
    main()
