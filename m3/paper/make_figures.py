# ----- OURS [paper] make_figures.py: the figures of our results section, sized for one AAAI column -----
"""From src/m3e (the m3 folder):

    python3 paper/make_figures.py                                    # -> paper/figures/team09_*.pdf
    python3 paper/make_figures.py --final logs/ours_bm/sim_trials.csv   # another set as "ours"

team09_qlearn.pdf     success of 20 greedy episodes every 1000 training episodes, one line per seed
team09_sim_paths.pdf  true paths of the simulated trials in the two worlds with chairs in the aisle (v2, v3):
                      top row the reference mission, bottom row ours (green: stopped in the doorway, red: failed)"""
import argparse
import csv
import glob
import json
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                                                  # noqa: E402
import numpy as np                                                               # noqa: E402

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(PKG, 'tools'))
from plot_trials import draw_map                                                 # noqa: E402
sys.path.insert(0, os.path.join(PKG, 'provided'))
from room206 import GridMap                                                      # noqa: E402

COL = 3.3                                    # inches: one column of the AAAI two-column format
plt.rcParams.update({'font.size': 8, 'font.family': 'serif', 'axes.titlesize': 8, 'legend.fontsize': 7,
                     'pdf.fonttype': 42, 'ps.fonttype': 42})     # TrueType fonts: no type 3 fonts in the PDF


def qlearn(logs, out):
    fig, ax = plt.subplots(figsize=(COL, 1.7))
    styles = ['-', '--', '-.', ':', (0, (5, 1))]
    for k, f in enumerate(sorted(glob.glob(os.path.join(logs, 'qlearn_[0-9].csv')))):
        d = np.loadtxt(f, delimiter=',', skiprows=1)
        ax.plot(d[:, 0] / 1000, d[:, 1], linestyle=styles[k % 5], color='k', lw=1, label=f'seed {k}')
    ax.set_xlabel('training episodes (thousands)')
    ax.set_ylabel('success of 20\ngreedy episodes')
    ax.set_ylim(-0.05, 1.05)
    ax.grid(lw=0.3)
    ax.legend(loc='lower right', ncol=2, frameon=False)
    fig.tight_layout(pad=0.2)
    fig.savefig(out, bbox_inches='tight', pad_inches=0.02)
    print('->', out)


def paths(rows_csv, mapf, out, worlds=('room206_v2', 'room206_v3')):
    m = GridMap(mapf)
    fig, axs = plt.subplots(len(rows_csv), len(worlds), figsize=(COL, 1.85 * len(rows_csv)), squeeze=False)
    for r, (name, path) in enumerate(rows_csv):
        recs = list(csv.DictReader(open(path)))
        d = os.path.dirname(path)
        for c, w in enumerate(worlds):
            ax = axs[r][c]
            draw_map(ax, m)
            rs = [x for x in recs if x['world'] == w]
            for x in rs:
                ok = x['success'] == '1'
                p = os.path.join(d, f'{w}_{x["k"]}.path.json')
                if os.path.exists(p):
                    pts = json.load(open(p))
                    ax.plot([q[1] for q in pts], [q[2] for q in pts], color='g' if ok else 'r',
                            lw=0.6, ls='-' if ok else '--')
                ax.plot(float(x['end_x']), float(x['end_y']), 'o' if ok else 'x', ms=2.5,
                        color='g' if ok else 'r')
            k = sum(x['success'] == '1' for x in rs)
            ax.set_title(f'{name}, {w.replace("room206_", "")}: {k}/{len(rs)}', pad=2)
            ax.set_aspect('equal')
            ax.set_xlim(-0.6, 9.0)
            ax.set_ylim(-0.2, 11.3)
            ax.tick_params(labelsize=6, pad=1)
            if c == 0:
                ax.set_ylabel('y (m)', labelpad=1)
            if r == len(rows_csv) - 1:
                ax.set_xlabel('x (m)', labelpad=1)
    fig.tight_layout(pad=0.2, h_pad=0.4, w_pad=0.4)
    fig.savefig(out, bbox_inches='tight', pad_inches=0.02)
    print('->', out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--logs', default=os.path.join(PKG, 'logs'))
    ap.add_argument('--reference', default=os.path.join(PKG, 'logs', 'sim_trials.csv'))
    ap.add_argument('--final', default=os.path.join(PKG, 'logs', 'ours_final', 'sim_trials.csv'))
    ap.add_argument('--final-name', default='ours')
    ap.add_argument('--map', default=os.path.join(PKG, 'worlds', 'map206_labels.csv'))
    ap.add_argument('-o', '--outdir', default=os.path.join(PKG, 'paper', 'figures'))
    a = ap.parse_args()
    os.makedirs(a.outdir, exist_ok=True)
    qlearn(a.logs, os.path.join(a.outdir, 'team09_qlearn.pdf'))
    paths([('reference', a.reference), (a.final_name, a.final)], a.map, os.path.join(a.outdir, 'team09_sim_paths.pdf'))


if __name__ == '__main__':
    main()
