#!/usr/bin/env python3
"""Milestone 2 Task 2: give AMCL a deliberately WRONG initial pose.

It waits for /truth and for AMCL to be active, then publishes /initialpose =
true pose + (dx, dy, dyaw) with covariance diag(var_xy, var_xy, var_yaw) (entries 0, 7, 35).
Defaults: (+0.5 m, -0.35 m, +0.35 rad) -> about 0.61 m and 20 deg wrong, covariance
(0.25, 0.25, 0.12) as the milestone asks (Lab 22's 0.06 is too small for this error).
AMCL only publishes map -> odom after it has a pose, and the rest of Nav2 waits for that
transform, so the message is re-sent until map -> odom exists. What was sent is written to
initial_pose.txt for the report.

Run:  ros2 run project1_bringup set_initial_pose --ros-args -p use_sim_time:=true \
        -p record:=/ws/project/m2/logs/initial_pose.txt
"""
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class SetInitialPose(Node):
    def __init__(self):
        super().__init__('set_initial_pose')
        self.dx = self.declare_parameter('dx', 0.5).value
        self.dy = self.declare_parameter('dy', -0.35).value
        self.dyaw = self.declare_parameter('dyaw', 0.35).value
        self.var_xy = self.declare_parameter('var_xy', 0.25).value
        self.var_yaw = self.declare_parameter('var_yaw', 0.12).value
        self.record = self.declare_parameter('record', '').value
        self.truth = None
        self.create_subscription(Odometry, '/truth', self.on_truth, 10)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.state = self.create_client(GetState, '/amcl/get_state')
        self.tf = Buffer()
        TransformListener(self.tf, self)

    def on_truth(self, m):
        p = m.pose.pose
        self.truth = (p.position.x, p.position.y, yaw_of(p.orientation))

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def amcl_active(self):
        if not self.state.wait_for_service(timeout_sec=0.5):
            return False
        fut = self.state.call_async(GetState.Request())
        end = time.time() + 2.0
        while not fut.done() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.done() and fut.result() is not None and fut.result().current_state.label == 'active'

    def have_map_odom(self):
        try:
            self.tf.lookup_transform('map', 'odom', Time())
            return True
        except Exception:
            return False

    def run(self):
        log = self.get_logger()
        while rclpy.ok() and self.truth is None:
            self.spin_for(0.2)
        log.info('waiting for AMCL to become active ...')
        while rclpy.ok() and not self.amcl_active():
            self.spin_for(1.0)
        x, y, th = self.truth
        gx, gy, gth = x + self.dx, y + self.dy, th + self.dyaw
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.pose.pose.position.x, m.pose.pose.position.y = gx, gy
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(gth / 2), math.cos(gth / 2)
        cov = [0.0] * 36
        cov[0], cov[7], cov[35] = self.var_xy, self.var_xy, self.var_yaw
        m.pose.covariance = cov
        for attempt in range(1, 16):
            m.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(m)
            log.info(f'initial pose #{attempt} sent: ({gx:+.2f}, {gy:+.2f}, {math.degrees(gth):+.1f} deg); '
                     f'truth ({x:+.2f}, {y:+.2f}, {math.degrees(th):+.1f} deg)')
            self.spin_for(2.0)
            if self.have_map_odom():
                break
        t = self.get_clock().now().nanoseconds * 1e-9
        err = math.hypot(self.dx, self.dy)
        txt = (f'initial pose sent at sim t = {t:.3f} s\n'
               f'truth   x={x:+.3f} y={y:+.3f} yaw={th:+.4f} rad\n'
               f'guess   x={gx:+.3f} y={gy:+.3f} yaw={gth:+.4f} rad\n'
               f'error   {err:.3f} m, {math.degrees(self.dyaw):.1f} deg\n'
               f'covariance  var_x=var_y={self.var_xy}  var_yaw={self.var_yaw}  '
               f'(sigma_xy={math.sqrt(self.var_xy):.2f} m, sigma_yaw={math.degrees(math.sqrt(self.var_yaw)):.1f} deg)\n')
        log.info('map -> odom is available: AMCL has its (wrong) initial pose.\n' + txt)
        if self.record:
            os.makedirs(os.path.dirname(self.record), exist_ok=True)
            with open(self.record, 'w') as f:
                f.write(txt)


def main():
    rclpy.init()
    n = SetInitialPose()
    try:
        n.run()
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
