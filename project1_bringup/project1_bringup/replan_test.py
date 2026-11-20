#!/usr/bin/env python3
"""Milestone 2 Task 4 (optional): replanning around a new obstacle, and an unreachable goal.

Part A: send goal G; after drop_after seconds spawn a 0.4 m box on the current global plan,
box_ahead metres ahead of the robot (gz service /world/<world>/create, as drop_box in Lab 22).
Every /plan message after the drop is compared with the plan in force at the drop: the first
plan with a pose more than 0.1 m from the old plan is the replan. Reported: t_replan - t_drop,
plan lengths before and after, and both plans (CSV, for a plot).
Part B: send a goal that cannot be reached (default: the center of the 4 m inner block) and
record the status, time, final distance and what Nav2's behavior tree did (from /rosout and the
action feedback's number_of_recoveries).

Run (Nav2 already running from m2_nav.launch.py, after nav_goals has finished):
  ros2 run project1_bringup replan_test --ros-args -p use_sim_time:=true
"""
import math
import os
import subprocess
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rcl_interfaces.msg import Log
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path

STATUS = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}
KEYWORDS = ('Running', 'spin', 'Spin', 'backup', 'BackUp', 'Backing', 'wait', 'Wait', 'clear', 'Clear',
            'failed', 'Failed', 'recover', 'Recover', 'abort', 'Abort', 'Goal')


def plan_xy(m):
    return [(q.pose.position.x, q.pose.position.y) for q in m.poses]


def length(p):
    return sum(math.dist(a, b) for a, b in zip(p, p[1:]))


class ReplanTest(Node):
    def __init__(self):
        super().__init__('replan_test')
        self.goal = list(self.declare_parameter('goal', [7.0, 0.0, 0.0]).value)
        self.bad_goal = list(self.declare_parameter('unreachable_goal', [3.5, 3.5, 0.0]).value)
        self.drop_after = self.declare_parameter('drop_after', 2.0).value
        self.box_ahead = self.declare_parameter('box_ahead', 1.5).value
        self.world = self.declare_parameter('world', 'room').value
        self.out_dir = self.declare_parameter('out_dir', '/ws/project/m2/logs').value
        self.truth, self.plan, self.plans = None, None, []
        self.rosout, self.recoveries, self.capture = [], 0, False
        self.create_subscription(Odometry, '/truth', self.on_truth, 10)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.create_subscription(Log, '/rosout', self.on_log, 100)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_truth(self, m):
        p = m.pose.pose.position
        self.truth = (p.x, p.y)

    def on_plan(self, m):
        if m.poses:
            self.plan = plan_xy(m)
            self.plans.append((self.now(), self.plan))

    def on_log(self, m):
        if self.capture and m.name in ('bt_navigator', 'behavior_server', 'planner_server', 'controller_server') \
                and any(k in m.msg for k in KEYWORDS):
            line = f'{m.stamp.sec + m.stamp.nanosec * 1e-9:.1f}  [{m.name}] {m.msg}'
            if not self.rosout or self.rosout[-1].split(']', 1)[-1] != line.split(']', 1)[-1]:
                self.rosout.append(line)

    def wait(self, cond):
        while rclpy.ok() and not cond():
            rclpy.spin_once(self, timeout_sec=0.05)

    def send(self, x, y, yaw):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = x, y
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        fut = self.client.send_goal_async(g, feedback_callback=self.on_fb)
        self.wait(fut.done)
        return fut.result()

    def on_fb(self, msg):
        self.recoveries = max(self.recoveries, msg.feedback.number_of_recoveries)

    def drop_box(self, name, x, y):
        sdf = (f"<sdf version='1.9'><model name='{name}'><static>true</static><pose>{x} {y} 0.2 0 0 0</pose>"
               "<link name='l'><collision name='c'><geometry><box><size>0.4 0.4 0.4</size></box></geometry></collision>"
               "<visual name='v'><geometry><box><size>0.4 0.4 0.4</size></box></geometry></visual></link></model></sdf>")
        r = subprocess.run(['gz', 'service', '-s', f'/world/{self.world}/create', '--reqtype', 'gz.msgs.EntityFactory',
                            '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', f'sdf: "{sdf}"'],
                           capture_output=True, text=True)
        return (r.stdout + r.stderr).strip()

    def run(self):
        log = self.get_logger()
        os.makedirs(self.out_dir, exist_ok=True)
        self.client.wait_for_server()
        self.wait(lambda: self.truth is not None)
        lines = []

        # ---------- Part A: replan around a dropped box ----------
        gx, gy, gyaw = self.goal
        log.info(f'Part A: goal ({gx:+.2f}, {gy:+.2f}); the box drops after {self.drop_after:.1f} s')
        h = self.send(gx, gy, gyaw)
        t_send = self.now()
        self.wait(lambda: self.now() - t_send >= self.drop_after and self.plan is not None)
        before = list(self.plan)
        # point on the plan box_ahead metres ahead of the robot
        s, bx, by = 0.0, before[-1][0], before[-1][1]
        for a, b in zip(before, before[1:]):
            s += math.dist(a, b)
            if s >= self.box_ahead:
                bx, by = b
                break
        log.info('>>> TAKE SCREENSHOT img/replan_before.png NOW (plan before the box)')
        reply = self.drop_box('surprise', round(bx, 2), round(by, 2))
        t_drop = self.now()
        n_plans = len(self.plans)
        log.info(f'box dropped at ({bx:+.2f}, {by:+.2f}), t_drop = {t_drop:.2f} s  [{reply}]')
        t_replan, after = None, None
        res = h.get_result_async()
        while rclpy.ok() and not res.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if t_replan is None and len(self.plans) > n_plans:
                for tp, p in self.plans[n_plans:]:
                    dev = max(min(math.dist(q, r) for r in before) for q in p)
                    if dev > 0.1:
                        t_replan, after = tp, p
                        log.info(f'>>> REPLAN after {t_replan - t_drop:.2f} s (max deviation {dev:.2f} m). '
                                 f'TAKE SCREENSHOT img/replan_after.png NOW')
                        break
                n_plans = len(self.plans)
        st = res.result().status
        lines += ['Part A: replanning around a box that is not on the map',
                  f'goal ({gx}, {gy}), box 0.4 m at ({bx:.2f}, {by:.2f}) dropped {self.drop_after} s after the goal',
                  f't_drop = {t_drop:.3f} s',
                  f't_replan = {t_replan:.3f} s' if t_replan else 't_replan = (no changed plan seen)',
                  f'reaction time t_replan - t_drop = {t_replan - t_drop:.3f} s' if t_replan else 'reaction time = n/a',
                  f'plan length before = {length(before):.3f} m',
                  f'plan length after  = {length(after):.3f} m' if after else 'plan length after = n/a',
                  f'result: {STATUS.get(st, st)}', '']
        with open(os.path.join(self.out_dir, 'replan_plans.csv'), 'w') as f:
            f.write('which,x,y\n')
            for x, y in before:
                f.write(f'before,{x:.3f},{y:.3f}\n')
            for x, y in (after or []):
                f.write(f'after,{x:.3f},{y:.3f}\n')
            f.write(f'box,{bx:.3f},{by:.3f}\n')

        # ---------- Part B: an unreachable goal ----------
        ux, uy, uyaw = self.bad_goal
        log.info(f'Part B: unreachable goal ({ux:+.2f}, {uy:+.2f}) - this can take a minute or two')
        self.recoveries, self.rosout, self.capture = 0, [], True
        t0 = self.now()
        h = self.send(ux, uy, uyaw)
        if h is None or not h.accepted:
            st, dt = 'REJECTED', 0.0
        else:
            res = h.get_result_async()
            self.wait(res.done)
            st, dt = STATUS.get(res.result().status, res.result().status), self.now() - t0
        self.spin_until(1.0)
        self.capture = False
        tx, ty = self.truth
        lines += ['Part B: unreachable goal',
                  f'goal ({ux}, {uy}) (center of the 4 m x 4 m inner block)',
                  f'result: {st} after {dt:.1f} s',
                  f'final distance robot -> goal: {math.hypot(tx - ux, ty - uy):.3f} m',
                  f'number_of_recoveries (action feedback): {self.recoveries}',
                  'behavior tree / server log lines:'] + ['  ' + l for l in self.rosout]
        txt = '\n'.join(lines) + '\n'
        with open(os.path.join(self.out_dir, 'replan.txt'), 'w') as f:
            f.write(txt)
        print(txt, flush=True)
        log.info(f'written {self.out_dir}/replan.txt and replan_plans.csv')

    def spin_until(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    rclpy.init()
    n = ReplanTest()
    try:
        n.run()
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
