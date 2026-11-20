#!/usr/bin/env python3
"""Milestone 2 Task 3: goal-to-goal autonomy (extends Lab 22 nav_goal.py to a goal list).

Waits until Nav2 is up and AMCL publishes map -> odom, waits start_delay seconds (time for the
'cloud_start' screenshot), then sends the goals one after another with NavigateToPose. While it
runs it prints the AMCL position error against /truth every 2 s, so you know when to take the
'cloud_mid' and 'cloud_end' screenshots. For each goal it writes one row of goals.csv:

  goal_x,goal_y,goal_yaw,status,time_s,path_m,err_xy_m,err_yaw_rad,first_plan_m,detours

status 4 = SUCCEEDED, 5 = CANCELED, 6 = ABORTED; path_m is the distance driven, summed from
/truth; the errors are the true final pose against the goal (map frame = world frame here).

Run:  ros2 run project1_bringup nav_goals --ros-args -p use_sim_time:=true \
        -p out:=/ws/project/m2/logs/goals.csv
"""
import math
import os
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from tf2_ros import Buffer, TransformListener

STATUS = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}
# around the loop, ending back at the start: (x, y, yaw)
GOALS = [7.0, 0.0, 1.5708,
         7.0, 7.0, 3.1416,
         3.5, 7.0, 3.1416,
         0.0, 7.0, -1.5708,
         0.0, 0.0, 0.0]


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def plan_length(m):
    p = [(q.pose.position.x, q.pose.position.y) for q in m.poses]
    return sum(math.dist(a, b) for a, b in zip(p, p[1:]))


class NavGoals(Node):
    def __init__(self):
        super().__init__('nav_goals')
        g = list(self.declare_parameter('goals', GOALS).value)
        self.goals = [(g[i], g[i + 1], g[i + 2]) for i in range(0, len(g) - 2, 3)]
        self.out = self.declare_parameter('out', '/ws/project/m2/logs/goals.csv').value
        self.start_delay = self.declare_parameter('start_delay', 15.0).value
        self.truth, self.s, self.first, self.last, self.detours = None, 0.0, None, None, 0
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(Odometry, '/truth', self.on_truth, 10)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_timer(2.0, self.report)
        self.t0 = None

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_truth(self, m):
        p = m.pose.pose
        cur = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.truth is not None and self.t0 is not None:
            self.s += math.hypot(cur[0] - self.truth[0], cur[1] - self.truth[1])
        self.truth = cur

    def on_plan(self, m):
        if not m.poses or self.t0 is None:
            return
        L = plan_length(m)
        if self.first is None:
            self.first = L
        else:
            left = self.last[0] - (self.s - self.last[1])
            if L - left > 0.25:
                self.detours += 1
                self.get_logger().info(f'detour: new plan {L:.2f} m, {L - left:.2f} m longer than the rest of the old one')
        self.last = (L, self.s)

    def amcl_error(self):
        if self.truth is None:
            return None
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time()).transform.translation
        except Exception:
            return None
        return math.hypot(t.x - self.truth[0], t.y - self.truth[1])

    def report(self):
        e = self.amcl_error()
        if e is not None:
            self.get_logger().info(f'AMCL position error vs truth: {e * 100:5.1f} cm')

    def wait(self, cond, period=0.1):
        while rclpy.ok() and not cond():
            rclpy.spin_once(self, timeout_sec=period)

    def run(self):
        log = self.get_logger()
        log.info('waiting for Nav2 (navigate_to_pose) ...')
        while rclpy.ok() and not self.client.wait_for_server(timeout_sec=1.0):
            rclpy.spin_once(self, timeout_sec=0.1)
        log.info('waiting for AMCL (map -> base_footprint) and /truth ...')
        self.wait(lambda: self.amcl_error() is not None)
        log.info(f'>>> TAKE SCREENSHOT img/cloud_start.png NOW (particle cloud at the start). '
                 f'First goal in {self.start_delay:.0f} s.')
        end = time.time() + self.start_delay
        self.wait(lambda: time.time() > end)
        os.makedirs(os.path.dirname(self.out), exist_ok=True)
        with open(self.out, 'w', buffering=1) as f:
            f.write('goal_x,goal_y,goal_yaw,status,time_s,path_m,err_xy_m,err_yaw_rad,first_plan_m,detours\n')
            for i, (xg, yg, psig) in enumerate(self.goals, 1):
                row = self.one_goal(i, xg, yg, psig)
                f.write(row + '\n')
        log.info(f'ALL GOALS DONE -> {self.out}. Take img/cloud_end.png if you have not yet. '
                 f'You can stop the launch with Ctrl-C (or run the optional replan_test first).')

    def one_goal(self, i, xg, yg, psig):
        log = self.get_logger()
        self.s, self.first, self.last, self.detours = 0.0, None, None, 0
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = xg, yg
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(psig / 2), math.cos(psig / 2)
        self.t0 = self.now()
        log.info(f'goal {i}/{len(self.goals)} ({xg:+.2f}, {yg:+.2f}, {math.degrees(psig):+.0f} deg) sent')
        if i == 2:
            log.info('>>> while the robot drives this goal, TAKE SCREENSHOT img/cloud_mid.png')
        fut = self.client.send_goal_async(g)
        self.wait(fut.done)
        h = fut.result()
        if h is None or not h.accepted:
            log.info('goal REJECTED')
            status, dt = 0, 0.0
        else:
            res = h.get_result_async()
            self.wait(res.done)
            status, dt = res.result().status, self.now() - self.t0
        tx, ty, tth = self.truth
        exy, eyaw = math.hypot(tx - xg, ty - yg), abs(wrap(tth - psig))
        log.info(f'goal {i}: {STATUS.get(status, status)} after {dt:.1f} s; drove {self.s:.2f} m; '
                 f'final error {exy * 100:.1f} cm, {math.degrees(eyaw):.1f} deg; {self.detours} detours')
        self.t0 = None
        fp = '' if self.first is None else f'{self.first:.3f}'
        return f'{xg},{yg},{psig},{status},{dt:.2f},{self.s:.3f},{exy:.4f},{eyaw:.4f},{fp},{self.detours}'


def main():
    rclpy.init()
    n = NavGoals()
    try:
        n.run()
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
