#!/usr/bin/env python3
"""Milestone 2: compute every number and plot of the report from the logs in m2/.

  logs/slam_run.csv (+ slam_jumps.csv) -> RMS SLAM / odometry error, loop-closure time and size,
                                          img/slam_error.png, img/map.png (map + route + closure)
  logs/amcl_run.csv (+ initial_pose.txt) -> t_conv, mean error after convergence, img/amcl_error.png
  logs/goals.csv                        -> goal table
  logs/replan.txt, replan_plans.csv     -> replan numbers, img/replan_plans.png
All results are written to m2/results.md (and printed). Missing logs are skipped.

Run:  ros2 run project1_bringup analyze --ros-args -p m2:=/ws/project/m2
  or: python3 -m project1_bringup.analyze /ws/project/m2
"""
import csv
import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

CONV_THRESHOLD = 0.15     # m, AMCL convergence threshold (milestone)
JUMP_POS, JUMP_YAW = 0.02, 1.0   # m, deg: a jump of map -> odom
REVISIT_DIST, REVISIT_GAP = 1.5, 30.0  # m, s: "returns to a place already mapped"


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def read_pose_csv(path):
    rows = list(csv.DictReader(open(path)))
    cols = ['t', 'tx', 'ty', 'tyaw', 'ox', 'oy', 'oyaw', 'sx', 'sy', 'syaw']
    return {c: np.array([float(r[c]) if r[c] != '' else np.nan for r in rows]) for c in cols}


def compose_inv(s, o):
    """C = S * O^-1 for 2-D poses (arrays): the map -> odom correction."""
    sx, sy, sth, ox, oy, oth = s[0], s[1], s[2], o[0], o[1], o[2]
    cth = sth - oth
    cx = sx - (np.cos(cth) * ox - np.sin(cth) * oy)
    cy = sy - (np.sin(cth) * ox + np.cos(cth) * oy)
    return cx, cy, wrap(cth)


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    tokens, i = [], 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    i += 1
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data[i:i + w * h], dtype=np.uint8).reshape(h, w)


def read_map_yaml(path):
    meta = {}
    for line in open(path):
        if ':' in line:
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    origin = [float(x) for x in meta['origin'].strip('[]').split(',')]
    return meta['image'], float(meta['resolution']), origin


def optimizer_runs(m2):
    """slam_toolbox's Ceres optimizer runs (loop closures), from logs/slam_terminal.txt.

    Ceres logs one 'preprocessor.cc' warning per optimization, stamped in UTC wall-clock time
    (Lab 19, Step 5). The pose logger's 'map->odom jump at t=<sim> s' lines carry the ROS wall
    stamp and the sim time. Each optimizer run is matched to the first jump logged within 3 s
    (wall clock) after it. Returns [(estimated sim time of the run, sim time of its jump or None)].
    """
    import re
    from datetime import datetime, timezone
    path = os.path.join(m2, 'logs', 'slam_terminal.txt')
    if not os.path.exists(path):
        return []
    walls, jumps = [], []
    for line in open(path, errors='ignore'):
        m = re.search(r'W(\d{8}) (\d\d:\d\d:\d\d\.\d+)\s+\d+ preprocessor\.cc', line)
        if m:
            dt = datetime.strptime(m.group(1) + ' ' + m.group(2), '%Y%m%d %H:%M:%S.%f').replace(tzinfo=timezone.utc)
            walls.append(dt.timestamp())
        m = re.search(r'\[(\d+\.\d+)\] \[pose_logger\]: map->odom jump at t=([\d.]+) s', line)
        if m:
            jumps.append((float(m.group(1)), float(m.group(2))))
    runs = []
    for w in walls:
        near = min(jumps, key=lambda j: abs(j[0] - w)) if jumps else None
        sim = near[1] - (near[0] - w) if near else float('nan')      # local wall -> sim offset
        after = [j for j in jumps if 0.0 <= j[0] - w <= 3.0]
        runs.append((sim, after[0][1] if after else None))
    return runs


def slam_section(m2, out):
    path = os.path.join(m2, 'logs', 'slam_run.csv')
    if not os.path.exists(path):
        return None
    d = read_pose_csv(path)
    ok = ~np.isnan(d['tx']) & ~np.isnan(d['ox']) & ~np.isnan(d['sx'])
    t = d['t'][ok]                      # sim time [s], the same clock as the terminal log
    tx, ty = d['tx'][ok], d['ty'][ok]
    es = np.hypot(d['sx'][ok] - tx, d['sy'][ok] - ty)
    eo = np.hypot(d['ox'][ok] - tx, d['oy'][ok] - ty)
    eys = np.degrees(np.abs(wrap(d['syaw'][ok] - d['tyaw'][ok])))
    eyo = np.degrees(np.abs(wrap(d['oyaw'][ok] - d['tyaw'][ok])))
    rms_s, rms_o = math.sqrt(np.mean(es ** 2)), math.sqrt(np.mean(eo ** 2))
    dist = float(np.sum(np.hypot(np.diff(tx), np.diff(ty))))
    # map -> odom correction and its jumps
    cx, cy, cth = compose_inv((d['sx'][ok], d['sy'][ok], d['syaw'][ok]), (d['ox'][ok], d['oy'][ok], d['oyaw'][ok]))
    dpos = np.hypot(np.diff(cx), np.diff(cy))
    dyaw = np.degrees(np.abs(wrap(np.diff(cth))))
    jumps = [k + 1 for k in range(len(dpos)) if dpos[k] > JUMP_POS or dyaw[k] > JUMP_YAW]
    # a jump is a loop closure candidate if the robot is near a place it passed > REVISIT_GAP s earlier
    revisit = []
    for k in jumps:
        earlier = t < t[k] - REVISIT_GAP
        if earlier.any() and np.min(np.hypot(tx[earlier] - tx[k], ty[earlier] - ty[k])) < REVISIT_DIST:
            revisit.append(k)
    # size of a jump: translation plus the displacement the rotation causes at the robot
    size = lambda k: dpos[k - 1] + math.radians(dyaw[k - 1]) * math.hypot(tx[k], ty[k])
    # Loop closure = the map -> odom jump caused by an optimizer run (Lab 19 method). Each optimizer
    # run is matched to the first jump within 3 s after it; without the terminal log, fall back to
    # the largest jump at a revisited place.
    runs = optimizer_runs(m2)
    lc_runs = []
    for r, tj in runs:
        k = min(jumps, key=lambda k: abs(t[k] - tj)) if (tj is not None and jumps) else None
        lc_runs.append((r, k if k is not None and abs(t[k] - tj) < 0.5 else None))
    matched = [k for _, k in lc_runs if k is not None]
    if matched:
        lc, lc_method = matched[0], 'first optimizer (Ceres) run'
    else:
        cand = revisit if revisit else jumps
        lc = max(cand, key=size) if cand else None
        lc_method = 'largest jump at a revisited place (no optimizer runs found in the terminal log)'
    # plot errors
    fig, ax = plt.subplots(figsize=(9, 4.2))
    ax.plot(t, eo * 100, label=f'odometry (RMS {rms_o * 100:.1f} cm)', color='tab:orange')
    ax.plot(t, es * 100, label=f'SLAM (RMS {rms_s * 100:.1f} cm)', color='tab:blue')
    for k in jumps:
        ax.axvline(t[k], color='gray', lw=0.6, alpha=0.5)
    if lc is not None:
        ax.axvline(t[lc], color='red', lw=1.5, label=f'loop closure t = {t[lc]:.1f} s')
    for r, _ in lc_runs:
        ax.axvline(r, color='purple', lw=1.0, ls=':')
    ax.set_xlabel('sim time [s]')
    ax.set_ylabel('position error vs. /truth [cm]')
    ax.set_title('Task 1: SLAM vs. odometry error (gray: map->odom jumps, purple: optimizer runs)')
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(m2, 'img', 'slam_error.png'), dpi=150)
    plt.close(fig)
    # map image with route and loop closure
    ymap = os.path.join(m2, 'maps', 'world_map.yaml')
    if os.path.exists(ymap):
        img_name, res, origin = read_map_yaml(ymap)
        img = read_pgm(os.path.join(os.path.dirname(ymap), img_name))
        h, w = img.shape
        ext = [origin[0], origin[0] + w * res, origin[1], origin[1] + h * res]
        fig, ax = plt.subplots(figsize=(7, 7))
        ax.imshow(img, cmap='gray', extent=ext, origin='upper', vmin=0, vmax=255)
        ax.plot(tx, ty, color='tab:green', lw=1.2, label='true route (/truth)')
        ax.plot(d['ox'][ok], d['oy'][ok], color='tab:orange', lw=0.8, ls='--', label='odometry')
        ax.plot(tx[0], ty[0], 'o', color='tab:green', ms=8, label='start')
        if lc is not None:
            ax.plot(tx[lc], ty[lc], '*', color='red', ms=18, label=f'loop closure (t = {t[lc]:.1f} s)')
        ax.set_xlabel('x [m] (map frame)')
        ax.set_ylabel('y [m]')
        ax.set_title('Task 1: SLAM map (slam_toolbox) with the tour')
        ax.legend(loc='upper right', fontsize=8)
        fig.tight_layout()
        fig.savefig(os.path.join(m2, 'img', 'map.png'), dpi=150)
        plt.close(fig)
    out += ['## Task 1: SLAM with a loop closure', '',
            f'Log: logs/slam_run.csv, {len(t)} rows over {t[-1] - t[0]:.1f} s (sim t = {t[0]:.1f} to {t[-1]:.1f} s), {dist:.1f} m driven (from /truth).', '',
            '| Estimate | RMS position error | mean | max | mean heading error | max heading error |',
            '|---|---|---|---|---|---|',
            f'| Odometry (odom -> base_footprint) | {rms_o * 100:.1f} cm | {np.mean(eo) * 100:.1f} cm | '
            f'{np.max(eo) * 100:.1f} cm | {np.mean(eyo):.2f} deg | {np.max(eyo):.2f} deg |',
            f'| SLAM (map -> base_footprint) | {rms_s * 100:.1f} cm | {np.mean(es) * 100:.1f} cm | '
            f'{np.max(es) * 100:.1f} cm | {np.mean(eys):.2f} deg | {np.max(eys):.2f} deg |', '',
            f'RMS SLAM error < RMS odometry error: **{"YES" if rms_s < rms_o else "NO"}**', '',
            f'map -> odom jumps (> {JUMP_POS * 100:.0f} cm or > {JUMP_YAW:.0f} deg between 0.2 s rows): {len(jumps)}']
    shown = sorted(set(sorted(jumps, key=size, reverse=True)[:10]) | set(matched) | ({lc} if lc is not None else set()))
    if len(shown) < len(jumps):
        out.append(f'(the {len(shown)} largest are listed; all of them are in logs/slam_jumps.csv)')
    for k in shown:
        tag = ' **<- loop closure**' if k == lc else (' (after an optimizer run)' if k in matched else (' (revisit)' if k in revisit else ''))
        out.append(f'- t = {t[k]:6.1f} s: {dpos[k - 1] * 100:5.1f} cm, {dyaw[k - 1]:5.2f} deg, '
                   f'robot at ({tx[k]:+.2f}, {ty[k]:+.2f}){tag}')
    if runs:
        out += ['', 'slam_toolbox optimizer (Ceres) runs, from logs/slam_terminal.txt: ' +
                ', '.join(f't = {r:.1f} s' + (f' (jump at t = {t[k]:.1f} s)' if k is not None else ' (no jump > 2 cm)')
                          for r, k in lc_runs)]
    if lc is not None:
        out += ['', f'**Loop closure** ({lc_method}): sim t = {t[lc]:.1f} s ({t[lc] - t[0]:.1f} s into the log), robot at '
                f'({tx[lc]:+.2f}, {ty[lc]:+.2f}); map -> odom jumped by {dpos[lc - 1] * 100:.1f} cm and '
                f'{dyaw[lc - 1]:.2f} deg. Correction after the jump: ({cx[lc]:+.3f} m, {cy[lc]:+.3f} m, '
                f'{math.degrees(cth[lc]):+.2f} deg).']
    out += ['', 'Plots: img/slam_error.png, img/map.png', '']
    return True


def amcl_section(m2, out):
    path = os.path.join(m2, 'logs', 'amcl_run.csv')
    if not os.path.exists(path):
        return None
    d = read_pose_csv(path)
    ok = ~np.isnan(d['tx']) & ~np.isnan(d['sx'])
    t = d['t'][ok] - d['t'][ok][0]
    e = np.hypot(d['sx'][ok] - d['tx'][ok], d['sy'][ok] - d['ty'][ok])
    ey = np.degrees(np.abs(wrap(d['syaw'][ok] - d['tyaw'][ok])))
    above = np.where(e >= CONV_THRESHOLD)[0]
    if len(above) == 0:
        kc = 0
    elif above[-1] + 1 < len(e):
        kc = above[-1] + 1
    else:
        kc = None
    fig, ax = plt.subplots(figsize=(9, 4.2))
    ax.plot(t, e * 100, color='tab:blue', label='AMCL position error')
    ax.axhline(CONV_THRESHOLD * 100, color='gray', ls='--', label=f'{CONV_THRESHOLD * 100:.0f} cm threshold')
    if kc is not None:
        ax.axvline(t[kc], color='red', label=f't_conv = {t[kc]:.1f} s')
    ax.set_xlabel('time since AMCL first published map -> odom [s]')
    ax.set_ylabel('|p_AMCL - p_truth| [cm]')
    ax.set_title('Task 2: AMCL position error from a wrong initial pose')
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(m2, 'img', 'amcl_error.png'), dpi=150)
    plt.close(fig)
    out += ['## Task 2: AMCL from a wrong initial pose', '']
    ip = os.path.join(m2, 'logs', 'initial_pose.txt')
    if os.path.exists(ip):
        out += ['```'] + open(ip).read().strip().splitlines() + ['```', '']
    out += [f'Log: logs/amcl_run.csv, {len(t)} rows over {t[-1]:.1f} s.',
            f'Initial AMCL error (first row): {e[0] * 100:.1f} cm, {ey[0]:.1f} deg.']
    if kc is None:
        out.append(f'**Not converged**: the error is still above {CONV_THRESHOLD * 100:.0f} cm at the end of the log.')
    else:
        out += [f'**t_conv = {t[kc]:.1f} s** (first time after which the error stays below '
                f'{CONV_THRESHOLD * 100:.0f} cm).',
                f'**Mean error after convergence = {np.mean(e[kc:]) * 100:.1f} cm** '
                f'(max {np.max(e[kc:]) * 100:.1f} cm; mean heading error {np.mean(ey[kc:]):.2f} deg).']
    out += ['', 'Plot: img/amcl_error.png; screenshots: img/cloud_start.png, cloud_mid.png, cloud_end.png', '']
    return True


def goals_section(m2, out):
    path = os.path.join(m2, 'logs', 'goals.csv')
    if not os.path.exists(path):
        return None
    rows = list(csv.DictReader(open(path)))
    names = {'4': 'SUCCEEDED', '5': 'CANCELED', '6': 'ABORTED'}
    out += ['## Task 3: goal-to-goal autonomy', '',
            '| # | goal (x, y, yaw) | status | time [s] | path driven [m] | final position error [cm] | final heading error [deg] |',
            '|---|---|---|---|---|---|---|']
    n_ok = 0
    for i, r in enumerate(rows, 1):
        st = names.get(r['status'], r['status'])
        n_ok += st == 'SUCCEEDED'
        out.append(f'| {i} | ({float(r["goal_x"]):.1f}, {float(r["goal_y"]):.1f}, '
                   f'{math.degrees(float(r["goal_yaw"])):.0f} deg) | {st} | {float(r["time_s"]):.1f} | '
                   f'{float(r["path_m"]):.2f} | {float(r["err_xy_m"]) * 100:.1f} | '
                   f'{math.degrees(float(r["err_yaw_rad"])):.1f} |')
    out += ['', f'{n_ok} of {len(rows)} goals reached (status SUCCEEDED; errors measured from /truth).', '']
    return True


def replan_section(m2, out):
    path = os.path.join(m2, 'logs', 'replan.txt')
    if not os.path.exists(path):
        return None
    out += ['## Task 4 (optional): replanning and recovery', '', '```'] + \
        open(path).read().strip().splitlines() + ['```', '']
    pp = os.path.join(m2, 'logs', 'replan_plans.csv')
    if os.path.exists(pp):
        rows = list(csv.DictReader(open(pp)))
        fig, ax = plt.subplots(figsize=(7, 4))
        for which, c in (('before', 'tab:blue'), ('after', 'tab:red')):
            p = np.array([[float(r['x']), float(r['y'])] for r in rows if r['which'] == which])
            if len(p):
                ax.plot(p[:, 0], p[:, 1], color=c, label=f'plan {which} the box')
        b = [r for r in rows if r['which'] == 'box']
        if b:
            bx, by = float(b[0]['x']), float(b[0]['y'])
            ax.add_patch(plt.Rectangle((bx - 0.2, by - 0.2), 0.4, 0.4, color='k', label='dropped box'))
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
        ax.legend()
        ax.set_title('Task 4: global plan before and after the box appears')
        fig.tight_layout()
        fig.savefig(os.path.join(m2, 'img', 'replan_plans.png'), dpi=150)
        plt.close(fig)
        out += ['Plot: img/replan_plans.png', '']
    return True


def analyze(m2):
    os.makedirs(os.path.join(m2, 'img'), exist_ok=True)
    out = ['# Milestone 2 results', '', 'Generated by `ros2 run project1_bringup analyze` from the logs in m2/logs.', '']
    done = [f(m2, out) for f in (slam_section, amcl_section, goals_section, replan_section)]
    if not any(done):
        out.append('No logs found.')
    txt = '\n'.join(out) + '\n'
    with open(os.path.join(m2, 'results.md'), 'w') as f:
        f.write(txt)
    print(txt)
    print(f'written {os.path.join(m2, "results.md")}')


def main():
    m2 = '/ws/project/m2'
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    for i, a in enumerate(sys.argv):
        if a.startswith('m2:='):
            m2 = a.split(':=', 1)[1]
    if args and not args[0].startswith('-') and ':=' not in args[0]:
        m2 = args[0]
    analyze(os.path.abspath(m2))


if __name__ == '__main__':
    main()
