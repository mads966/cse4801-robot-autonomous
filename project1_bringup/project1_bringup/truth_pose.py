#!/usr/bin/env python3
"""Ground truth: the robot's true pose from Gazebo, republished as /truth (Lab 19, with a world
parameter as asked in Milestone 2).

Gazebo publishes the pose of every moving model on /world/<world>/dynamic_pose/info; the ros_gz
bridge (started by the M2 launch files) turns it into a tf2_msgs/TFMessage whose first transform
is the robot (the only moving model) in the world frame. The robot spawns at the world origin, so
the world frame equals the SLAM / AMCL map frame and /truth is stamped in 'map'.

Gazebo's /odom is NOT ground truth: it integrates wheel rotation, so wheel slip becomes error.

Run:  ros2 run project1_bringup truth_pose --ros-args -p use_sim_time:=true [-p world:=room]
"""
import math
from collections import deque

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage


class TruthPose(Node):
    def __init__(self):
        super().__init__('truth_pose')
        world = self.declare_parameter('world', 'room').value
        self.frame = self.declare_parameter('frame_id', 'map').value
        self.hist = deque()                          # (t, x, y, unwrapped yaw)
        self.vx = self.wz = 0.0
        self.pub = self.create_publisher(Odometry, '/truth', 10)
        self.create_subscription(TFMessage, f'/world/{world}/dynamic_pose/info', self.cb, 10)

    def cb(self, m):
        if not m.transforms:
            return
        tr = m.transforms[0].transform               # the robot model
        q = tr.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if self.hist and t < self.hist[-1][0]:       # clock went back: simulation restarted
            self.hist.clear()
        if self.hist:                                # unwrap, so differences stay small
            yaw += 2 * math.pi * round((self.hist[-1][3] - yaw) / (2 * math.pi))
        self.hist.append((t, tr.translation.x, tr.translation.y, yaw))
        while self.hist[-1][0] - self.hist[0][0] > 0.1:
            self.hist.popleft()
        t0, x0, y0, th0 = self.hist[0]
        dt = t - t0
        o = Odometry()
        o.header.stamp = now.to_msg()
        o.header.frame_id = self.frame
        o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = tr.translation.x, tr.translation.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        if dt > 0.02:
            c, s = math.cos(yaw), math.sin(yaw)
            self.vx = (c * (tr.translation.x - x0) + s * (tr.translation.y - y0)) / dt
            self.wz = (yaw - th0) / dt
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.vx, self.wz
        self.pub.publish(o)


def main():
    rclpy.init()
    try:
        rclpy.spin(TruthPose())
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
