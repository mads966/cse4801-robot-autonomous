# ----- [Step 3] model_test.py: the learned table against greedy-on-D, in the model -----
"""Both policies from the marked start in the grid model: on the true cell, on the mode cell of a particle belief
(pomcp.ParticleBelief, 300 particles, updated with the model and the observations of env.step), and with the world
set to NOISY (moves fail three times as often as in training) while the belief keeps the training model.

    python3 tools/model_test.py [--q q206.npy] [--n 30] [--latex paper/model_table.tex]"""
import argparse
import os
import sys

import numpy as np

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(PKG, 'm3e'))
from qlearn import (A, GridMap, Room206Nav, NOISY, doorway, start_state, greedy, greedy_d,       # noqa: E402
                    rollout)
from pomcp import ParticleBelief                                                    # noqa: E402


def mode(bel):
    v, c = np.unique(np.array(bel.particles), axis=0, return_counts=True)
    return tuple(int(x) for x in v[np.argmax(c)])


def on_belief(world, model, policy, s0, seed, n_part=300, max_steps=200):
    """One episode acting on s_hat, the cell holding the most particles: (success, return, bumps, steps)."""
    rng = np.random.default_rng(seed)
    bel = ParticleBelief([s0] * n_part, np.random.default_rng(seed + 7))
    s, ret, bumps = s0, 0.0, 0
    for t in range(max_steps):
        a = A[policy(mode(bel))]
        s, o, r, done = world.step(s, a, rng)
        ret, bumps = ret + r, bumps + o[0]
        if done:
            return True, ret, bumps, t + 1
        bel.update(model, a, o)
    return False, ret, bumps, max_steps


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--q', default=os.path.join(PKG, 'q206.npy'))
    ap.add_argument('--n', type=int, default=30)
    ap.add_argument('--map', default=os.path.join(PKG, 'worlds', 'map206_labels.csv'))
    ap.add_argument('--latex')
    a = ap.parse_args()
    m = GridMap(a.map)
    model, noisy = Room206Nav(m, doorway(m)), Room206Nav(m, doorway(m), NOISY)
    s0 = start_state(m)
    pols = {'Q table': greedy(np.load(a.q)), 'greedy on D': lambda s: greedy_d(model, s)}
    rows = []
    for pn, pol in pols.items():
        for cond, run in (('true cell', lambda k: rollout(model, pol, s0, np.random.default_rng(100 + k))),
                          ('belief', lambda k: on_belief(model, model, pol, s0, 300 + k)),
                          ('belief, NOISY', lambda k: on_belief(noisy, model, pol, s0, 300 + k))):
            R = np.array([run(k) for k in range(a.n)], dtype=float)
            rows.append((pn, cond, int(R[:, 0].sum()), R[:, 1].mean(), R[:, 2].mean()))
            print(f'{pn:12s} {cond:14s} reached {rows[-1][2]:2d}/{a.n}  return {rows[-1][3]:6.1f}  '
                  f'bumps {rows[-1][4]:.2f}', flush=True)
    if a.latex:
        os.makedirs(os.path.dirname(a.latex) or '.', exist_ok=True)
        with open(a.latex, 'w') as f:
            f.write('\\begin{tabular}{llrrr}\n\\hline\nPolicy & State & Reached & Return & Bumps \\\\\n\\hline\n')
            for pn, cond, k, ret, b in rows:
                f.write(f'{pn} & {cond} & {k}/{a.n} & {ret:.1f} & {b:.2f} \\\\\n')
            f.write('\\hline\n\\end{tabular}\n')


if __name__ == '__main__':
    main()
