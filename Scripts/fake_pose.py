#!/usr/bin/env python3
"""Ground truth: the robot's true pose from Gazebo, republished as /truth.

Gazebo publishes the pose of every moving entity on /world/room/dynamic_pose/info;
the ros_gz bridge (started by helpers.sh) turns it into a tf2_msgs/TFMessage,
whose first transform is the air_bot model in the world frame.  This node
republishes it as nav_msgs/Odometry on /truth, with the yaw rate obtained by
differencing the heading over 0.1 s.  If the simulation is restarted while
this node keeps running, simulated time jumps back to 0; the node then drops
its history instead of publishing a yaw rate of 0 until the clock catches up.

Gazebo's /odom is NOT ground truth: it integrates the wheel rotation, so any
wheel slip -- mostly in turns -- goes into it as error.

Run:  python3 truth_pose.py --ros-args -p use_sim_time:=true
"""
import math
from collections import deque

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseWithCovarianceStamped



class FakePose(Node):
    def __init__(self):
        super().__init__('truth_pose')
        self.hist = deque()                          # (t, x, y, unwrapped yaw)
        self.vx = self.wz = 0.0                      # last velocity estimate
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(TFMessage, '/world/room/dynamic_pose/info', self.cb, 10)

    def cb(self, m):
        if not m.transforms:
            return
        tr = m.transforms[0].transform               # the air_bot model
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
        o = PoseWithCovarianceStamped()
        o.header.stamp = now.to_msg()
        o.header.frame_id = 'map'
        o.pose.pose.position.x, o.pose.pose.position.y = tr.translation.x + 0.5, tr.translation.y + 0.35
        yaw += 0.35
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        
##        if dt > 0.02:
##            c, s = math.cos(yaw), math.sin(yaw)
##            self.vx = (c * (tr.translation.x - x0) + s * (tr.translation.y - y0)) / dt
##            self.wz = (yaw - th0) / dt
##        o.twist.twist.linear.x, o.twist.twist.angular.z = self.vx, self.wz

        o.pose.covariance[0] = 0.25
        o.pose.covariance[7] = 0.25
        o.pose.covariance[35] = 0.12

        self.pub.publish(o)
        rclpy.shutdown()


def main():
    rclpy.init()
    node = FakePose()
    rclpy.spin(node)
    node.destroy_node()


if __name__ == '__main__':
    main()
