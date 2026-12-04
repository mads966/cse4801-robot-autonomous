# ----- OURS [video] animate_trial.py: one simulated trial as a video, with the particles and the chosen actions -----
"""For the demo video (Deliverables): the belief and the decisions of one trial, frame by frame.

    # 1. one trial of the final mission, the particles saved every 0.1 m driven
    docker run --rm -e ROS_DOMAIN_ID=12 -v "$PWD:/m3e" air-robotics:create3 /m3e/sim/in_sim.sh room206_v3 7.900 8.900 3.1416 \\
        python3 /m3e/trial.py room206_v3 0 /m3e/logs/video/sim_trials.csv --q /m3e/q206_sim.npy --bump-memory \\
        --slip-aware --dump-particles /m3e/logs/video/p_v3_0 --dump-every 0.1
    # 2. the video
    python3 tools/animate_trial.py logs/video/room206_v3_0.log logs/video/p_v3_0 -o logs/video/sim_trial_v3_0.mp4

Each frame: the map, the particles (blue), the true pose (black +), the estimated cell s_hat (orange square), the
action chosen at the last decision (red arrow), and the time, P(doorway) and the last status line. Written as MP4
when ffmpeg is installed, otherwise as an animated GIF."""
import argparse
import glob
import os
import re
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                                                  # noqa: E402
import numpy as np                                                               # noqa: E402
from matplotlib import animation                                                 # noqa: E402

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(PKG, 'tools'))
sys.path.insert(0, os.path.join(PKG, 'provided'))
from plot_trials import COLORS                                                   # noqa: E402
from room206 import GridMap                                                      # noqa: E402

DEC = re.compile(r'\[\s*([\d.]+)\] DECIDE (\w+) s_hat=\((\d+),(\d+),(\w)\) a=(\w)(\d)')
LINE = re.compile(r'\[\s*([\d.]+)\] (\S+).*P\(doorway\)=([\d.]+)')
EVENT = re.compile(r'\[\s*([\d.]+)\] ((?:BUMP|MEMORY|EDGE|DOORCHECK|ANCHOR|STOP|TIMEOUT|CONTACT)[^\n]*?)(?: gt=|$)')
DIRV = {'E': (1, 0), 'N': (0, 1), 'W': (-1, 0), 'S': (0, -1)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('log')
    ap.add_argument('particles')
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--map', default=os.path.join(PKG, 'worlds', 'map206_labels.csv'))
    ap.add_argument('--fps', type=int, default=8)
    a = ap.parse_args()
    m = GridMap(a.map)
    dumps = sorted(glob.glob(os.path.join(a.particles, 'particles_*.npz')),
                   key=lambda f: float(re.findall(r'particles_([\d.]+)\.npz', f)[0]))
    if not dumps:
        raise SystemExit(f'no particles_*.npz in {a.particles}')
    frames = [dict(np.load(f)) for f in dumps]
    txt = open(a.log, errors='replace').read().splitlines()
    decs = [(float(g[0]), g[1], int(g[2]), int(g[3]), g[5], int(g[6])) for g in (DEC.search(x).groups()
                                                                                for x in txt if DEC.search(x))]
    pdoor = [(float(mt.group(1)), float(mt.group(3))) for mt in (LINE.search(x) for x in txt) if mt]
    events = [(float(mt.group(1)), mt.group(2).strip()) for mt in (EVENT.search(x) for x in txt) if mt]
    gts = np.array([f['gt'] for f in frames])

    fig, ax = plt.subplots(figsize=(5.2, 6.4))
    img = np.array([[COLORS.get(int(v), (1, 0, 1)) for v in row] for row in m.g])
    ext = (m.x0, m.x0 + m.res * m.nx, m.y0, m.y0 + m.res * m.ny)

    def draw(n):
        f = frames[n]
        t = float(f['t'])
        ax.clear()
        ax.imshow(img, origin='lower', interpolation='nearest', alpha=0.7, extent=ext)
        ax.plot(gts[:n + 1, 0], gts[:n + 1, 1], 'k-', lw=0.6, alpha=0.6, label='true path')
        ax.scatter(f['x'], f['y'], s=1, c='tab:blue', alpha=0.25, label='particles')
        ax.plot(*f['gt'], 'k+', ms=12, mew=2, label='true pose')
        past = [d for d in decs if d[0] <= t]
        if past:
            _, why, i, j, d, k = past[-1]
            cx, cy = m.center(i, j)
            ax.add_patch(plt.Rectangle((cx - m.res / 2, cy - m.res / 2), m.res, m.res, fill=False, ec='tab:orange',
                                       lw=2, label='estimated cell'))
            dx, dy = DIRV[d]
            ax.arrow(cx, cy, 0.2 * k * dx, 0.2 * k * dy, color='r', width=0.03, head_width=0.15,
                     length_includes_head=True, label=f'action {d}{k} ({why})')
        pd = [v for tt, v in pdoor if tt <= t]
        ev = [e for tt, e in events if tt <= t]
        ax.set_title(f't = {t:5.1f} s   P(doorway) = {pd[-1] if pd else 0:.2f}\n'
                     f'{(ev[-1][:60] if ev else "")}', fontsize=8)
        ax.set_xlim(-1.0, 9.2)
        ax.set_ylim(-0.4, 11.4)
        ax.set_aspect('equal')
        ax.legend(loc='lower left', fontsize=6, framealpha=0.8)

    anim = animation.FuncAnimation(fig, draw, frames=len(frames), interval=1000 / a.fps)
    out = a.out
    try:
        anim.save(out, writer=animation.FFMpegWriter(fps=a.fps, bitrate=1800))
    except Exception as e:                                       # no ffmpeg: an animated GIF instead
        out = os.path.splitext(out)[0] + '.gif'
        print(f'MP4 failed ({type(e).__name__}); writing {out}')
        anim.save(out, writer=animation.PillowWriter(fps=a.fps))
    print(f'{len(frames)} frames, {len(decs)} decisions -> {out}')


if __name__ == '__main__':
    main()
