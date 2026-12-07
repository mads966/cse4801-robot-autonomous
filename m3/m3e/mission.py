# ----- [Step 2] The IR classes and the particle filter on the known map -----
"""Milestone 3E reference mission: from the marked start beside the instructor's cabinet, reach the door of room 206
and stop in the doorway, by executing a Q-table learned in the grid model of the room (m3e/qlearn.py, Step 3) on the
cell estimated by a particle filter.

Sensors (the real robot's topics): /ir_intensity (7 IR proximity readings, range about 0.2 m), /hazard_detection
(bumps), /imu (heading), /odom (distance driven). Command: /cmd_vel (TwistStamped; -p stamped:=false gives Twist,
for Humble firmware).

The file is one class per step of the assignment, joined by the node class Mission at the end:
  Room206Filter (Step 2) the filter's model (x, y, heading bias) for provided/particle_filter.py
  Localization  (Step 2) the IR classes of each sensor group, fed to the particle filter
  Execution     (Step 4) argmax Q on the estimated cell, the executor with its wall servo, the bump reflex,
                the door check, the stopping rule and the move statistics
  Safety        (Step 6) speed limits, the stale-sensor stop, the zero command on exit
  Mission       (Step 7) the node: subscriptions, the cmd_vel type parameter, the main loop

Run (simulation):   python3 m3e/mission.py --debug-gt --ros-args -p use_sim_time:=true
Run (robot):        ros2 run m3e mission --calib logs/ir_calib.json --ros-args -p use_sim_time:=false -p stamped:=false
One macro-action (Step 9, move statistics on the robot):  ... mission --one-move 0 2   (east, 2 cells), then STOP
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from irobot_create_msgs.msg import HazardDetectionVector, IrIntensityVector


def package_dir():
    """src/m3e when run from the source tree (python3 m3e/mission.py), else the installed share/m3e."""
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if os.path.isdir(os.path.join(here, 'provided')):
        return here
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory('m3e')


PKG = package_dir()
sys.path.insert(0, os.path.join(PKG, 'provided'))
from room206 import GridMap, Room206Nav, P_C_GIVEN_MAP, FLAT, DIRS, INF, doorway               # noqa: E402
from particle_filter import FilterModel, ParticleFilter                                         # noqa: E402

# IR model (Equation 2): I = I0 exp(-r / SCALE), r the distance from the bumper; no return below I_MIN. These are the
# simulator's values. On the robot, --calib loads one (I0, SCALE) per sensor, fitted by tools/ir_calib.py (Step 9).
I0, SCALE, I_MIN = 3500.0, 0.0365, 25
CALIB = {}                     # sensor name -> (I0, SCALE); filled from --calib
R_ROBOT = 0.17                 # robot radius; the IR sensors sit on the bumper, at this distance from the center

GROUPS = {'L': ('side_left', 'left'), 'F': ('front_left', 'front_center_left', 'front_center_right'),
          'R': ('front_right', 'right')}
GROUP_DIR = {'L': math.pi / 2, 'F': 0.0, 'R': -math.pi / 2}       # direction of each group, relative to the heading
FLAT_C, LEG_C, NONE_C = 0, 1, 2                                   # the class C, as the columns of P_C_GIVEN_MAP

N_PART = 1000
Q_ALONG = 0.02                 # m of standard deviation per sqrt(m) driven, along and across the motion
Q_BIAS = 0.008                 # rad per sqrt(m) driven: random walk of each particle's heading bias
BIAS0 = 0.045                  # rad, initial spread of the heading bias (the robot is placed by hand, up to 4 deg)
SIGMA_R = 0.03                 # m, side wall range: IR against the map (IR noise plus the grid's wall placement)
FLOOR_R = 0.05                 # likelihood floor, for a wall seen behind a chair that the map does not have
CONTACT_S = 1.0                # OURS (--slip-aware): s after a bump during which the robot counts as in contact
KICK_SD = 0.05                 # OURS (--slip-aware): m, scatter of the particles at the start of a contact
SIDE_SIN = {'side_left': math.sin(math.radians(75)), 'left': math.sin(math.radians(50)),
            'right': math.sin(math.radians(75)), 'front_right': math.sin(math.radians(50))}


def ir_range(name, i):
    """Distance (m) from the bumper to what the sensor sees, by inverting Equation 2; None when there is no return."""
    i0, s = CALIB.get(name, (I0, SCALE))
    return -s * math.log(i / i0) if i >= I_MIN else None


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def window_classes(samples, bumps):
    """The class C of each IR group over one window. samples: a list of {sensor: range or None}; bumps: the bumper
    zones hit. flat if two or more sensors of the group returned at the same time (a wall, the cabinet), leg if one
    did, none otherwise; a bump in the group's zone counts as a leg unless the group already saw a flat surface."""
    out = {}
    for g, names in GROUPS.items():
        most = max((sum(1 for k in names if smp.get(k) is not None) for smp in samples), default=0)
        c = FLAT_C if most >= 2 else (LEG_C if most == 1 else NONE_C)
        out[g] = LEG_C if g in bumps and c == NONE_C else c
    return out


class Room206Filter(FilterModel):
    """The filter's model on the known map (the general filter is provided/particle_filter.py). A particle is
    (x, y, b): the position in the room's frame and a heading bias b, so that its heading is theta + b, theta the
    IMU heading. The control is u = (ds, theta). The observations z are:
        ('classes', c, theta)       the class C of each IR group over one window
        ('range', side, r, theta)   a wall seen by a side IR group at r from the robot's center"""

    def __init__(self, m):
        self.m = m

    def transition(self, P, u, rng):
        """ds along each particle's heading, plus noise growing with sqrt(ds); the bias takes a random walk.
        OURS (--slip-aware): u = (ds, theta, contact). In contact (just after a bump, or something within 7 cm in
        front) the wheels can turn without the robot moving, so a particle moves forward only the fraction P['k'] of
        ds; u = ('kick', sd) starts a contact: every particle is scattered by sd and draws its own fraction
        k ~ U(0, 1), kept for the whole contact (a new draw per odometry message would average out to ds / 2)."""
        n = len(P['x'])
        if u[0] == 'kick':
            P['x'] += u[1] * rng.standard_normal(n)
            P['y'] += u[1] * rng.standard_normal(n)
            P['k'] = rng.random(n)
            return
        ds, theta = u[0], u[1]
        contact = len(u) > 2 and u[2]
        s = math.sqrt(abs(ds))
        P['b'] += Q_BIAS * s * rng.standard_normal(n)
        th = theta + P['b']
        if contact and ds > 0:
            if 'k' not in P:
                P['k'] = rng.random(n)
            da = ds * P['k'] + Q_ALONG * s * rng.standard_normal(n)
        else:
            da = ds + Q_ALONG * s * rng.standard_normal(n)
        dl = Q_ALONG * s * rng.standard_normal(n)
        P['x'] += da * np.cos(th) - dl * np.sin(th)
        P['y'] += da * np.sin(th) + dl * np.cos(th)

    def likelihood(self, P, z):
        if z[0] == 'classes':
            # prod over the groups of P_C_GIVEN_MAP[map class beside the particle, C]
            _, c, theta = z
            like = np.ones(len(P['x']))
            for g, v in c.items():
                like *= P_C_GIVEN_MAP[self.m.class_at(P['x'], P['y'], theta + P['b'] + GROUP_DIR[g]), v]
            return like
        if z[0] == 'range':
            # N(r_IR - r_map(particle); SIGMA_R) against the first mapped flat surface on that side, floor FLOOR_R
            _, side, r, theta = z
            rm = self.map_ranges(P['x'], P['y'], theta + P['b'] + (math.pi / 2 if side == 'L' else -math.pi / 2))
            like = np.where(np.isnan(rm), FLOOR_R, np.exp(-0.5 * ((r - np.nan_to_num(rm)) / SIGMA_R) ** 2))
            return np.maximum(like, FLOOR_R)
        raise ValueError(z[0])

    def valid(self, P):
        """Zero weight inside walls, tables and chair strips."""
        i, j = self.m.cells(P['x'], P['y'])
        return ~self.m.occ[i, j]

    def recover(self, P, w, rng):
        """Every particle ruled out: spread the belief around its mean (sd 0.3 m), keeping the biases."""
        x, y = float(w @ P['x']), float(w @ P['y'])
        n = len(w)
        return dict(P, x=x + 0.3 * rng.standard_normal(n), y=y + 0.3 * rng.standard_normal(n))

    def map_ranges(self, x, y, a, reach=0.5):
        """Distance from each particle to the first mapped flat surface along a, NaN when none or not flat."""
        out = np.full(len(x), np.nan)
        live = np.ones(len(x), bool)
        c, s = np.cos(a), np.sin(a)
        for k in range(1, int(reach / 0.02) + 1):
            i, j = self.m.cells(x + 0.02 * k * c, y + 0.02 * k * s)
            hit = live & self.m.occ[i, j]
            out[hit & (self.m.cls[i, j] == FLAT)] = 0.02 * k
            live &= ~hit
        return out


class Localization:
    """Sensor callbacks, the IR classes, and the node's side of the filter: it feeds the odometry and the windows to
    ParticleFilter(Room206Filter) and reads the belief from it."""

    # --- sensors
    def on_ir(self, m):
        self.t_ir = self.now()
        self.ir = {r.header.frame_id.replace('ir_intensity_', ''): ir_range(
            r.header.frame_id.replace('ir_intensity_', ''), r.value) for r in m.readings
            if r.header.frame_id.startswith('ir_intensity_')}
        self.samples.append(dict(self.ir))

    def on_hazard(self, m):
        for d in m.detections:
            if d.type == d.BUMP:
                if self.a.slip_aware and self.now() - self.t_bump > CONTACT_S:   # OURS: a new contact
                    self.pf.predict(('kick', KICK_SD))
                    self.n_kick += 1
                f = d.header.frame_id
                self.zone = ('L' if 'left' in f and 'front' not in f else
                             'R' if 'right' in f and 'front' not in f else 'F')
                self.bumps.add(self.zone)
                self.t_bump = self.now()

    def on_imu(self, m):
        q = m.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.yaw0 is None:
            self.yaw0 = yaw
        self.theta = wrap(yaw - self.yaw0 + self.start[2])

    def on_odom(self, m):
        self.t_odom = self.now()
        p, q = m.pose.pose.position, m.pose.pose.orientation
        oyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.odom_prev is not None and self.yaw0 is not None:
            dx, dy = p.x - self.odom_prev[0], p.y - self.odom_prev[1]
            self.predict(dx * math.cos(oyaw) + dy * math.sin(oyaw))   # signed distance along the heading
        self.odom_prev = (p.x, p.y)

    def side_range(self, side):
        """Distance from the robot's center to a wall on that side, from the side IR sensors (None: no return).
        The side sensors look 75 and 50 degrees off the heading, so a range r is r sin(angle) across."""
        names = ('side_left', 'left') if side == 'L' else ('right', 'front_right')
        d = [R_ROBOT * SIDE_SIN[k] + self.ir[k] * SIDE_SIN[k] for k in names if self.ir.get(k) is not None]
        return min(d) if d else None

    def front(self):
        r = [self.ir.get(k) for k in ('front_left', 'front_center_left', 'front_center_right')]
        r = [x for x in r if x is not None]
        return min(r) if r else None

    # --- the filter
    def init_particles(self, a):
        n, r = N_PART, self.rng
        self.pf = ParticleFilter(Room206Filter(self.m), {'x': a.start[0] + a.start_sigma * r.standard_normal(n),
                                                          'y': a.start[1] + a.start_sigma * r.standard_normal(n),
                                                          'b': BIAS0 * r.standard_normal(n)}, rng=r)

    def predict(self, ds):
        """At every /odom message: the motion update with the distance driven and the IMU heading."""

        ds *= self.a.odom_scale#added
        self.travel += abs(ds)
        self.dist += abs(ds)
        if ds != 0.0:
            contact = self.a.slip_aware and (self.now() - self.t_bump < CONTACT_S or
                                             (self.front() is not None and self.front() < self.a.front_stop))   # OURS
            self.pf.predict((ds, self.theta, contact))

    def window(self):
        """Close the window every 0.1 m driven or 0.35 rad turned: classify each group and correct the belief."""
        if self.travel < 0.1 and abs(wrap(self.theta - self.theta_win)) < 0.35:
            return
        if not self.samples:
            return
        c = window_classes(self.samples, self.bumps)
        self.feat = {g: 'fln'[v] for g, v in c.items()}
        if self.a.log_windows:             # the classes, heading, belief and true pose (tools/class_check.py)
            x, y = self.mean()
            print('WIN ' + json.dumps(dict(t=round(self.now() - (self.t0 or self.now()), 2), c=self.feat,
                                           th=round(self.theta, 3), est=(round(x, 3), round(y, 3)),
                                           sd=round(self.spread(), 3), gt=self.gt)), flush=True)
        self.correct_classes(c)
        self.correct_ranges()
        self.samples, self.bumps, self.travel, self.theta_win = [], set(), 0.0, self.theta

    def correct(self, z, why):
        if not self.pf.update(z):
            self.log(f'RESET belief ({why})')

    def correct_classes(self, c):
        self.correct(('classes', c, self.theta), 'classes')

    def correct_ranges(self):
        for side in ('L', 'R'):
            r = self.side_range(side)
            if r is not None:
                self.correct(('range', side, r, self.theta), 'range ' + side)

    def mean(self):
        return self.pf.mean('x', 'y')

    def spread(self):
        """RMS radius of the belief: the root-mean-square distance of the particles from their mean."""
        return self.pf.spread('x', 'y')

    def cells(self):
        return self.m.cells(self.pf.P['x'], self.pf.P['y'])

    def mode_cell(self):
        return self.pf.mode(self.cells(), self.m.occ.shape)

    def s_hat(self):
        """The robot's state for the policy: the cell holding the most particles, and the heading index nearest to
        the mean heading (0 E, 1 N, 2 W, 3 S)."""
        i, j = self.mode_cell()
        h = int(round((self.theta + self.pf.mean('b')) / (math.pi / 2))) % 4
        return i, j, h

    def p_region(self):
        """P(robot in the doorway): the weight of the particles within 0.25 m of the door's center."""
        x0, y0 = self.door_c
        return self.pf.mass(np.hypot(self.pf.P['x'] - x0, self.pf.P['y'] - y0) <= 0.25)

    def near_door(self):
        """Particles from which a left wall ending while heading north is the door's south jamb."""
        x0, y0 = self.door_c
        x, y = self.pf.P['x'], self.pf.P['y']
        return (x < x0 + 0.75) & (y > y0 - 0.95) & (y < y0 + 0.1)

    def publish_belief(self):
        """Once a second: the belief as an OccupancyGrid on /m3e/belief (for RViz) and a status line."""
        if self.t0 is None:
            return
        h = self.pf.histogram(self.cells(), self.m.occ.shape)
        g = OccupancyGrid()
        g.header.frame_id = 'map'
        g.header.stamp = self.get_clock().now().to_msg()
        g.info.resolution, g.info.width, g.info.height = self.m.res, self.m.nx, self.m.ny
        g.info.origin.position.x, g.info.origin.position.y = self.m.x0, self.m.y0
        g.info.origin.orientation.w = 1.0
        g.data = np.clip(np.round(100 * h / max(h.max(), 1e-9)), 0, 100).astype(np.int8).flatten().tolist()
        self.pub_b.publish(g)
        if self.a.dump_particles and self.dist >= self.next_dump:      # for tools/belief_check.py: every 2 m
            os.makedirs(self.a.dump_particles, exist_ok=True)
            np.savez(os.path.join(self.a.dump_particles, f'particles_{self.next_dump:04.1f}.npz'), x=self.pf.P['x'],
                     y=self.pf.P['y'], w=self.pf.w, gt=np.array(self.gt or (np.nan, np.nan)), t=self.now() - self.t0,
                     cell=np.array(self.m.center(*self.mode_cell())))
            self.next_dump += self.a.dump_every
        if not self.done:
            x, y = self.mean()
            gt = f' gt=({self.gt[0]:.2f},{self.gt[1]:.2f})' if self.gt else ''
            print(f'[{self.now() - self.t0:7.1f}] {self.act} est=({x:.2f},{y:.2f},{self.theta:.2f}) '
                  f'P(doorway)={self.p_region():.2f} sd={self.spread():.2f} feat={self.feat}{gt}', flush=True)


# ----- [Step 4] Executing the Q-table: the executor, the door check, the stopping rule and the move statistics -----
R_REF = 0.13                   # m, side IR range held by the wall servo (center 0.30 m from the wall: mid-cell)
A = Room206Nav.actions         # the 8 macro-actions (d, k), in the order of the Q-table's last axis
try:
    from m3e.qlearn import greedy_d          # ros2 run m3e mission
except ImportError:
    from qlearn import greedy_d              # python3 m3e/mission.py


class Execution:
    """One decision per macro-action: a = argmax Q[s_hat], driven in closed loop on the belief; the bump reflex,
    the door check and the stop are taken outside the table."""

    def step(self):
        """The control loop (20 Hz)."""
        if self.done or self.yaw0 is None or self.odom_prev is None:
            return
        t = self.now()
        if self.t0 is None:
            self.t0 = t
            self.log(f'START est={self.mean()} P(doorway)={self.p_region():.2f}')
        if self.stale(t):
            return
        self.window()
        if t - self.t0 > self.a.timeout:
            self.finish('TIMEOUT')
            return
        if self.act is None:
            self.send(0.0, 0.0)
            self.end_move()
            if self.a.one_move and self.n_dec >= 1:
                self.finish('STOP one move')
                return
            if self.p_region() >= self.a.p_star:              # Equation 1: p_star = c_F / (c_F + c_M)
                self.finish('STOP')
                return
            self.begin(self.decide())
            return
        if self.act == 'door':
            self.door_check(t)
        else:
            self.execute(t)

    def decide(self):
        """argmax Q[s_hat]; in a state whose Q entries were never updated (all 0), the action toward the lowest D."""
        if self.a.one_move:
            self.n_dec += 1                  # OURS: the reference never counted this decision, so 'STOP one move' never fired
            return tuple(self.a.one_move)
        i, j, h = self.snap(*self.s_hat())
        q = self.Q[i, j, h]
        if np.all(q == 0.0):
            a, why = greedy_d(self.model, (i, j, h)), 'UNVISITED'
            self.n_unvisited += 1
        else:
            a, why = int(np.argmax(q)), 'Q'
        if self.a.bump_memory and self.found.any() and self.blocked(i, j, A[a]):     # OURS: bump memory
            a2 = greedy_d(self.model, (i, j, h))           # around the found obstacles, on the updated D
            if a2 is not None:
                a, why = a2, 'AVOID'
                self.n_avoid += 1
        self.n_dec += 1
        x, y = self.mean()
        self.log(f'DECIDE {why} s_hat=({i},{j},{"ENWS"[h]}) a={"ENWS"[A[a][0]]}{A[a][1]} '
                 f'Q=[{" ".join(f"{v:.0f}" for v in q)}] est=({x:.2f},{y:.2f}) P(doorway)={self.p_region():.2f}')
        return A[a]

    def snap(self, i, j, h):
        """A cell where the model's robot does not fit (next to an obstacle) is replaced by the nearest neighbor
        where it does; the real robot fits there when it is within a few cm of the cell's edge."""
        if self.model.ok[i, j]:
            return i, j, h
        for di, dj in ((0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            a, b = i + di, j + dj
            if 0 <= a < self.m.ny and 0 <= b < self.m.nx and self.model.ok[a, b]:
                return a, b, h
        return i, j, h

    def begin(self, a):
        """Target: k cells in direction d from the cell of the belief mean, laterally at the center of the most
        likely cell (the mode), which a belief split between two columns does not average away."""
        d, k = a
        i, j = self.m.cell(*self.mean())
        mi, mj = self.mode_cell()
        di, dj = DIRS[d]
        i, j = (i + k * di, mj) if di else (mi, j + k * dj)
        self.act, self.sub = a, dict(phase='turn', tgt=self.m.center(i, j), t=self.now(), bump=False)
        self.move0 = (a, self.gt)

    def end_move(self):
        """Move statistics (simulation): the commanded k, and from the ground truth the cells actually moved along
        the direction and the offset across it, as MOVE lines (trial.py writes them to logs/moves_sim.csv)."""
        if self.move0 is None:
            return
        (d, k), g0 = self.move0
        self.move0 = None
        if g0 is None or self.gt is None:
            return
        di, dj = DIRS[d]
        (i0, j0), (i1, j1) = self.m.cell(*g0), self.m.cell(*self.gt)
        along = (i1 - i0) * di + (j1 - j0) * dj
        across = (j1 - j0) * di - (i1 - i0) * dj
        self.log(f'MOVE d={d} k={k} along={along} across={across} bump={int(self.sub.get("bump", False))}')

    def turn_to(self, ang):
        """Rotate in place toward ang; True once aligned."""
        e = wrap(ang - self.theta)
        if abs(e) < 0.04:
            return True
        self.send(0.0, max(-self.W_MAX, min(self.W_MAX, 2.5 * e)) if abs(e) > 0.15 else max(0.25, 1.5 * abs(e))
                  * math.copysign(1, e))
        return False

    def contact(self, t):
        return t - self.t_bump < 0.3 or (self.front() is not None and self.front() < self.a.front_stop)

    def execute(self, t):
        """Drive the macro-action: turn to its direction, then pursue the target cell's center (steering toward a
        point at least 0.25 m ahead on the move's line); on a contact, back off 6 cm (the reflex). The bump zone
        enters the next window as a leg, which corrects the belief."""
        d, _ = self.act
        s = self.sub
        ang = d * math.pi / 2
        if s['phase'] == 'turn':
            if not self.turn_to(ang):
                return
            s['phase'] = 'drive'
        if s['phase'] == 'back':
            if self.dist - s['d0'] < 0.06:
                self.send(-0.06, 0.0)
                return
            self.act = None
            return
        if self.watch_door(d) and self.pf.mass(self.near_door()) >= 0.3:
            self.end_move()
            self.act, self.sub = 'door', dict(phase='north', d0=self.dist, **self.edge)
            self.door_check(t)
            return
        if self.contact(t):
            self.send(0.0, 0.0)
            self.log(f'BUMP zone {self.zone}' if t - self.t_bump < 0.3 else 'CONTACT front IR')
            s['phase'], s['d0'], s['bump'] = 'back', self.dist, True
            if self.a.bump_memory:                         # OURS: bump memory
                self.remember_bump(t - self.t_bump < 0.3, d)
            return
        x, y = self.mean()
        ux, uy = math.cos(ang), math.sin(ang)
        ex, ey = s['tgt'][0] - x, s['tgt'][1] - y
        along, lat = ex * ux + ey * uy, -ex * uy + ey * ux
        if along < 0.02 or t - s['t'] > 10.0:
            self.send(0.0, 0.0)
            self.act = None
            return
        bias = self.lat_bias if self.a.bump_memory and self.dist < self.bias_until else 0.0   # OURS
        lat = self.wall_servo(x, y, ang, lat, bias)
        want = ang + math.atan2(lat, max(along, 0.25))
        self.send(min(self.V_MAX, 0.6 * along + 0.04), 2.5 * wrap(want - self.theta))

    def wall_servo(self, x, y, ang, lat, bias=0.0):
        """Lateral error (m, positive to the left) from the side IR when the map has a wall beside the move: hold
        the side range at R_ROBOT + R_REF instead of following the belief. OURS: bias (m, positive to the left) shifts
        the held line away from a side that bumped; beside a wall the held range shrinks or grows by it, but the
        bumper stays at least 5 cm from the wall."""
        for side, sgn in (('L', 1.0), ('R', -1.0)):
            rm = self.map_range(x, y, ang + sgn * math.pi / 2)
            if rm is None:                         # no wall within 0.6 m on this side of the map
                continue
            r = self.side_range(side)              # the IR range when the wall is seen, else the map's
            ref = max(R_ROBOT + 0.05, R_ROBOT + self.a.r_ref - sgn * bias)
            return sgn * max(-0.1, min(0.1, (r if r is not None else rm) - ref))
        return lat + bias

    # --- OURS: bump memory (--bump-memory). A fixed table chooses the same action every time it estimates the same
    # cell, so an unmapped chair is hit again and again (12 times in our first trial). Two remedies:
    #   side bump (zone L or R): the next BIAS_RUN m are driven BIAS_STEP further from that side (up to BIAS_MAX);
    #   front bump: the cell of the contact point becomes a found obstacle of the model (Room206Nav.update), D is
    #   recomputed, and an action of the table that would enter that cell is replaced by greedy-on-D around it.
    BIAS_STEP, BIAS_MAX, BIAS_RUN = 0.04, 0.10, 0.6

    def remember_bump(self, bumper, d):
        if bumper and self.zone in ('L', 'R'):
            step = self.BIAS_STEP if self.zone == 'R' else -self.BIAS_STEP
            if self.dist >= self.bias_until:
                self.lat_bias = 0.0
            self.lat_bias = max(-self.BIAS_MAX, min(self.BIAS_MAX, self.lat_bias + step))
            self.bias_until = self.dist + self.BIAS_RUN
            self.log(f'MEMORY side bump {self.zone}: hold {abs(self.lat_bias):.2f} m to the '
                     f'{"left" if self.lat_bias > 0 else "right"} for {self.BIAS_RUN} m')
            return
        # The found obstacle is the cell that the blocked action was entering, seen from the cell the decision used
        # (s_hat, the most likely cell): the belief's mean can be far off by then, because the wheels keep turning
        # against the obstacle and the odometry counts motion that did not happen (0.42 m in room206_v3_0).
        si, sj, _ = self.snap(*self.s_hat())
        di, dj = DIRS[d]
        i, j = si + di, sj + dj
        if not (0 <= i < self.m.ny and 0 <= j < self.m.nx) or self.m.occ[i, j] or self.model.goal[i, j]:
            return
        if self.found[i, j]:                       # already known: the next decision avoids it
            return
        self.found[i, j] = True
        self.model.update(self.found)
        if self.model.D[si, sj] >= INF / 2:        # the found cells cut the robot off from the door: forget them
            self.found[:] = False
            self.model.update(self.found)
            self.log(f'MEMORY found obstacle ({i},{j}) would block the way: forgotten, all found cells cleared')
            return
        self.log(f'MEMORY found obstacle at cell ({i},{j}) = ({self.m.center(i, j)[0]:.2f},{self.m.center(i, j)[1]:.2f})')

    def blocked(self, i, j, a):
        """True when the macro-action a = (d, k) from cell (i, j) enters a found obstacle."""
        di, dj = DIRS[a[0]]
        for n in range(1, a[1] + 1):
            ii, jj = i + n * di, j + n * dj
            if 0 <= ii < self.m.ny and 0 <= jj < self.m.nx and self.found[ii, jj]:
                return True
        return False

    def map_range(self, x, y, a, reach=0.6):
        """Distance from (x, y) along direction a to the first mapped wall or other flat surface (None when the
        first obstacle within reach is not flat, or there is none)."""
        for k in range(1, int(reach / 0.02) + 1):
            i, j = self.m.cell(x + 0.02 * k * math.cos(a), y + 0.02 * k * math.sin(a))
            if self.m.occ[i, j]:
                return 0.02 * k if self.m.cls[i, j] == FLAT else None
        return None

    def watch_door(self, heading):
        """Track the left wall while heading north; return True once when it ends after a run (an EDGE)."""
        if heading != 1:
            self.door_ev = None
            return False
        if self.door_ev is None:
            self.door_ev, self.side_r = dict(run=0.0, d=self.dist, lost=0.0), []
        ev = self.door_ev
        dd, ev['d'] = self.dist - ev['d'], self.dist
        r = self.side_range('L')
        if r is not None:
            ev['run'] += dd + ev['lost']
            ev['lost'] = 0.0
            self.side_r = (self.side_r + [r])[-20:]
            return False
        ev['lost'] += dd
        if ev['run'] > 0.05 and ev['lost'] >= 0.04:                   # 4 cm without a return: the wall ended
            self.log(f'EDGE left wall ended after {ev["run"]:.2f} m')
            self.edge = dict(run=ev['run'], xw=float(np.median(self.side_r)) if self.side_r else None)
            self.door_ev = None                                          # one event per wall end
            return True
        if ev['lost'] >= 0.04:
            ev['run'], ev['lost'] = 0.0, 0.0
        return False

    def door_check(self, t):
        """The left wall ended while heading north near the door. Drive on until the north wall is within IR range.
        A door-sized opening (0.5-1.1 m, after a wall run of at least 0.3 m) closed by a wall in front is the door:
        the pose is then fixed from the two walls, and the robot turns west, drives to the door's center and STOPs.
        Anything else (a chair's last leg, a long opening) returns control to the table."""
        s = self.sub
        x0, y0 = self.door_c
        if s['phase'] == 'north':
            gap = self.dist - s['d0']
            f = self.front()
            closed = t - self.t_bump < 0.3 or (f is not None and f < 0.15)
            if not closed and gap < 1.1:
                self.send(0.08, 2.5 * wrap(math.pi / 2 - self.theta))
                return
            self.send(0.0, 0.0)
            door = closed and 0.5 <= gap <= 1.1 and s['run'] >= 0.3
            self.log(f'DOORCHECK run={s["run"]:.2f} gap={gap:.2f} front={closed} -> {"door" if door else "other"}')
            if not door:
                self.act = None
                return
            yn = self.a.north_wall - R_ROBOT - (f if f is not None and not t - self.t_bump < 0.3 else 0.0)
            x_b = self.mean()[0]
            xw = x_b if s['xw'] is None else self.a.west_wall + s['xw']
            if abs(xw - x_b) > 0.25 or self.map_range(x_b, self.mean()[1] - 0.5, math.pi) is None:
                xw = x_b                           # the wall that ended was not the west wall: keep the belief's x
            self.pf.replace(x=xw + 0.02 * self.rng.standard_normal(N_PART),
                            y=yn + 0.02 * self.rng.standard_normal(N_PART))
            self.log(f'ANCHOR pose=({xw:.2f},{yn:.2f}) from the west and north walls')
            s['phase'] = 'turn'
        if s['phase'] == 'turn':
            if not self.turn_to(math.pi):
                return
            s['phase'] = 'west'
        x, y = self.mean()
        if x - x0 > 0.01 and not t - self.t_bump < 0.3:
            self.send(min(0.1, 0.6 * (x - x0) + 0.03), 2.5 * wrap(math.pi + math.atan2(y - y0, 0.3) - self.theta))
            return
        self.finish('STOP door')

    def log(self, s):
        """A status line on /m3e/status (trial.py and the bag record it) and on the console."""
        msg = String()
        msg.data = s
        self.status.publish(msg)
        gt = f' gt=({self.gt[0]:.2f},{self.gt[1]:.2f})' if self.gt else ''
        print(f'[{self.now() - (self.t0 or self.now()):7.1f}] {s}{gt}', flush=True)

    def finish(self, why):
        self.stop()
        x, y = self.mean()
        self.log(f'{why} est=({x:.2f},{y:.2f}) P(doorway)={self.p_region():.2f} decisions={self.n_dec} '
                 f'unvisited={self.n_unvisited}' + (f' avoid={self.n_avoid} found={int(self.found.sum())}'
                                                    if self.a.bump_memory else '')
                 + (f' contacts={self.n_kick}' if self.a.slip_aware else ''))
        self.done = True


# ----- [Step 6] Safety: speed limits, the stale-sensor stop and the zero command on exit -----
class Safety:
    """The robot's limits are 0.2 m/s and 1.2 rad/s; the mission stays below them. A Wi-Fi drop silences /ir_intensity
    or /odom: the robot then stops and waits. stop() is called by finish() and by main()'s finally block."""
    V_MAX, W_MAX = 0.15, 1.0
    STALE = 0.5                    # s without /ir_intensity or /odom (laptop receive times)

    def send(self, v, w):
        v = float(max(-self.V_MAX, min(self.V_MAX, v)))
        w = float(max(-self.W_MAX, min(self.W_MAX, w)))
        if self.stamped:
            t = TwistStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.twist.linear.x, t.twist.angular.z = v, w
        else:
            t = Twist()
            t.linear.x, t.angular.z = v, w
        self.cmd.publish(t)

    def stale(self, t):
        """True (and a zero command) when a sensor has been silent for STALE seconds."""
        """
        if t - min(self.t_ir or 0, self.t_odom or 0) > self.STALE:
            if not self.waiting:
                self.log('WAIT sensors silent')
            self.waiting = True
            self.send(0.0, 0.0)
            return True
        self.waiting = False
        return False
        """
        age_ir = t - self.t_ir if self.t_ir else float('inf')
        age_odom = t - self.t_odom if self.t_odom else float('inf')
        if max(age_ir, age_odom) > self.STALE:
            if not self.waiting:
                self.log(f'WAIT sensors silent: ir {age_ir:.1f}s odom {age_odom:.1f}s')
            self.waiting = True
            self.send(0.0, 0.0)
            return True
        if self.waiting:
            self.log('RESUME sensors back')
        self.waiting = False
        return False

    def stop(self):
        for _ in range(3):
            self.send(0.0, 0.0)


# ----- [Step 7] The node: subscriptions, the cmd_vel type parameter and the main loop -----
class Mission(Node, Localization, Execution, Safety):
    def __init__(self, a):
        super().__init__('m3e_mission')
        # Humble firmware takes geometry_msgs/Twist on /cmd_vel, the simulation and newer firmware TwistStamped.
        # A publisher of the wrong type fails silently (the robot does not move), so the type is a parameter.
        self.stamped = self.declare_parameter('stamped', True).value
        self.a = a
        self.m = GridMap(a.map)
        self.start = tuple(a.start)
        self.rng = np.random.default_rng(a.seed)
        self.init_particles(a)
        self.Q = np.load(a.q)                                        # (ny, nx, 4, 8), from m3e/qlearn.py
        self.yaw0, self.theta, self.theta_win = None, a.start[2], a.start[2]
        self.odom_prev = None
        self.travel, self.dist = 0.0, 0.0                            # dist: total |odometry|
        self.samples, self.bumps, self.t_bump, self.zone = [], set(), -9.0, 'F'
        self.ir, self.t_ir, self.t_odom, self.waiting = {}, None, None, False
        self.feat = {}
        self.act, self.sub, self.move0 = None, {}, None
        self.door_ev, self.side_r = None, []
        self.done, self.t0, self.gt = False, None, None
        self.n_dec, self.n_unvisited, self.next_dump = 0, 0, 0.0
        self.found = np.zeros(self.m.occ.shape, bool)                # OURS: bump memory (--bump-memory)
        self.lat_bias, self.bias_until, self.n_avoid = 0.0, 0.0, 0
        self.n_kick = 0                                              # OURS: contacts seen (--slip-aware)
        self.door_c = tuple(a.door)
        self.model = Room206Nav(self.m, doorway(self.m, self.door_c, radius=0.25))   # for ok, D and the fallback
        q = qos_profile_sensor_data
        self.create_subscription(IrIntensityVector, '/ir_intensity', self.on_ir, q)
        self.create_subscription(HazardDetectionVector, '/hazard_detection', self.on_hazard, q)
        self.create_subscription(Imu, '/imu', self.on_imu, q)
        self.create_subscription(Odometry, '/odom', self.on_odom, q)
        if a.debug_gt:                                               # simulation only, for the logs; never used
            self.create_subscription(Odometry, '/sim_ground_truth_pose', lambda m: setattr(
                self, 'gt', (round(m.pose.pose.position.x, 3), round(m.pose.pose.position.y, 3))), q)
        self.cmd = self.create_publisher(TwistStamped if self.stamped else Twist, '/cmd_vel', 10)
        self.status = self.create_publisher(String, '/m3e/status', 10)
        self.pub_b = self.create_publisher(OccupancyGrid, '/m3e/belief', 1)
        self.create_timer(0.05, self.step)
        self.create_timer(1.0, self.publish_belief)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9


def arguments(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default=os.path.join(PKG, 'worlds', 'map206_labels.csv'))
    ap.add_argument('--q', default=os.path.join(PKG, 'q206.npy'), help='the learned table (m3e/qlearn.py)')
    ap.add_argument('--start', type=float, nargs=3, default=(7.9, 8.9, math.pi))
    ap.add_argument('--start-sigma', type=float, default=0.1)
    ap.add_argument('--door', type=float, nargs=2, default=(-0.075, 10.65), help='door center (site.yaml)')
    ap.add_argument('--north-wall', type=float, default=11.1, help='y of the north wall inside face')
    ap.add_argument('--west-wall', type=float, default=0.0, help='x of the west wall inside face')
    ap.add_argument('--p-star', type=float, default=0.8, help='c_F / (c_F + c_M)')
    ap.add_argument('--r-ref', type=float, default=R_REF, help='side IR range held by the wall servo (Step 9)')
    ap.add_argument('--calib', help='IR calibration JSON of tools/ir_calib.py (Step 9)')
    ap.add_argument('--one-move', type=int, nargs=2, metavar=('D', 'K'),
                    help='execute only the macro-action (d, k) and STOP (Step 9, real move statistics)')
    ap.add_argument('--bump-memory', action='store_true',
                    help='OURS: shift away from a side bump, route around a front bump (off = the reference)')
    ap.add_argument('--slip-aware', action='store_true',
                    help='OURS: in contact, trust only part of the wheel motion and scatter the belief (off = the reference)')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--timeout', type=float, default=600.0)
    ap.add_argument('--debug-gt', action='store_true', help='simulation: log /sim_ground_truth_pose')
    ap.add_argument('--log-windows', action='store_true', help='print the classes of every window (WIN lines)')
    ap.add_argument('--dump-particles', metavar='DIR', help='save the particles every 2 m driven (Step 2)')
    ap.add_argument('--dump-every', type=float, default=2.0,
                    help='OURS: m driven between two particle dumps (2 m in the reference; 0.1 for a video)')
    ap.add_argument('--odom-scale', type=float, default=1.0, help='multiplier on the distance from /odom (tape / odom, from tools/odom_check.py)')
    ap.add_argument('--front-stop', type=float, default=0.07,
                help='m: a front IR range below this counts as a contact, like a bump')
    return ap.parse_known_args(argv)


def main():
    global I_MIN
    a, ros = arguments()
    if a.calib:
        c = json.load(open(a.calib))
        CALIB.update({k: (v['I0'], v['s']) for k, v in c['sensors'].items()})
        I_MIN = c.get('I_min', I_MIN)
    # Without SignalHandlerOptions.NO, rclpy shuts the context down on Ctrl-C before the finally block runs, and
    # the zero command never reaches the robot.
    rclpy.init(args=ros, signal_handler_options=SignalHandlerOptions.NO)
    n = Mission(a)
    try:
        while rclpy.ok() and not n.done:
            rclpy.spin_once(n, timeout_sec=0.1)
    except KeyboardInterrupt:
        n.log('ABORT (Ctrl-C)')
    finally:
        n.stop()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
