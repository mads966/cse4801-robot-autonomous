#!/usr/bin/env python3
"""Lab 15: drive air_bot once around the room, clear of both obstacles.

Visits the corners of a 4 m x 4 m square centred on the room, (2,-2) -> (2,2) ->
(-2,2) -> (-2,-2) -> (2,-2), turning in place at each corner, then stops.
It steers by the true pose (/truth, from truth_pose.py), so the route is the
same whatever the odometry does; the robot spawns at the origin facing +x.

Run:  python3 tour.py --ros-args -p use_sim_time:=true
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

WAYPOINTS = [(2.0, -2.0), (2.0, 2.0), (-2.0, 2.0), (-2.0, -2.0), (2.0, -2.0)]


class Tour(Node):
    def __init__(self):
        super().__init__('tour')
        self.declare_parameter('v', 0.25)             # cruise speed [m/s]
        self.v = self.get_parameter('v').value
        self.pose, self.k, self.dist, self.last = None, 0, 0.0, None
        self.create_subscription(Odometry, '/truth', self.on_odom, 10)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.05, self.tick)

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def tick(self):
        if self.pose is None:
            return
        x, y, th = self.pose
        if self.last is None:
            self.t0 = self.get_clock().now()
        else:
            self.dist += math.hypot(x - self.last[0], y - self.last[1])
        self.last = (x, y)
        gx, gy = WAYPOINTS[self.k]
        d = math.hypot(gx - x, gy - y)
        err = math.atan2(math.sin(math.atan2(gy - y, gx - x) - th), math.cos(math.atan2(gy - y, gx - x) - th))
        cmd = Twist()
        if d < 0.10:                                  # reached: next waypoint
            self.get_logger().info(f'waypoint {self.k + 1}/{len(WAYPOINTS)} ({gx:+.0f}, {gy:+.0f}) reached')
            self.k += 1
            if self.k == len(WAYPOINTS):
                self.cmd.publish(cmd)
                t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
                self.get_logger().info(f'DONE: {self.dist:.1f} m in {t:.0f} s')
                raise SystemExit
            return
        cmd.angular.z = max(-0.8, min(0.8, 2.0 * err))
        if abs(err) < 0.2:                            # roughly facing it: drive
            cmd.linear.x = min(self.v, 0.5 * d + 0.05)
        self.cmd.publish(cmd)


def main():
    rclpy.init()
    node = Tour()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
