# ----- OURS [Step 3] seed_compare.py: the reference training against ours, over all 5 seeds -----
"""Model test of every seed's table (not only the saved median one), for the reference training and for our
localization-aware training, so that the comparison does not hang on one seed. qlearn.py saves every seed's table as
logs/qtable<tag>_<seed>.npy; the tables of --tag _sel (p_loc = 0, the reference training) and --tag _locsel
(p_loc = 0.3) are used by default.

    python3 tools/seed_compare.py [--tags _sel:reference _locsel:ours_p0.3] [--n 30] [--latex paper/seed_table.tex]

Per table: 30 greedy episodes on the true cell, on a particle belief, and on a belief in the NOISY world (the test
episodes of tools/model_test.py); then the totals and means over the seeds."""
import argparse
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(PKG, 'm3e'))
sys.path.insert(0, os.path.join(PKG, 'tools'))
from qlearn import GridMap, Room206Nav, NOISY, doorway, start_state, greedy, rollout      # noqa: E402
from model_test import on_belief                                                           # noqa: E402

CONDS = ('true cell', 'belief', 'belief, NOISY')


def test_table(args):
    path, n, mapf = args
    m = GridMap(mapf)
    model, noisy = Room206Nav(m, doorway(m)), Room206Nav(m, doorway(m), NOISY)
    s0, pol = start_state(m), greedy(np.load(path))
    out = []
    for cond, run in zip(CONDS, (lambda k: rollout(model, pol, s0, np.random.default_rng(100 + k)),
                                 lambda k: on_belief(model, model, pol, s0, 300 + k),
                                 lambda k: on_belief(noisy, model, pol, s0, 300 + k))):
        R = np.array([run(k) for k in range(n)], dtype=float)
        out.append((int(R[:, 0].sum()), R[:, 1].mean(), R[:, 2].mean()))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tags', nargs='+', default=['_sel:reference', '_locsel:ours_p0.3'])
    ap.add_argument('--seeds', type=int, default=5)
    ap.add_argument('--n', type=int, default=30)
    ap.add_argument('--logs', default=os.path.join(PKG, 'logs'))
    ap.add_argument('--map', default=os.path.join(PKG, 'worlds', 'map206_labels.csv'))
    ap.add_argument('-j', type=int, default=4, help='tables tested in parallel')
    ap.add_argument('--latex')
    a = ap.parse_args()
    jobs, names = [], []
    for t in a.tags:
        tag, name = t.split(':')
        for s in range(a.seeds):
            p = os.path.join(a.logs, f'qtable{tag}_{s}.npy')
            if not os.path.exists(p):
                raise SystemExit(f'missing {p}: train with  python3 m3e/qlearn.py --tag {tag} ...')
            jobs.append((p, a.n, a.map))
            names.append((name, s))
    with ProcessPoolExecutor(a.j) as ex:
        res = list(ex.map(test_table, jobs))
    summary = {}
    for (name, s), r in zip(names, res):
        print(f'{name:16s} seed {s}: ' + ' | '.join(f'{c} {k}/{a.n} ret {ret:7.1f} bumps {b:5.2f}'
                                                   for c, (k, ret, b) in zip(CONDS, r)), flush=True)
        summary.setdefault(name, []).append(r)
    rows = []
    for name, rs in summary.items():
        rs = np.array(rs, dtype=float)                     # seeds x conditions x (reached, return, bumps)
        cells = [(int(rs[:, c, 0].sum()), len(rs) * a.n, rs[:, c, 1].mean(), rs[:, c, 2].mean())
                 for c in range(len(CONDS))]
        rows.append((name, cells))
        print(f'{name:16s} ALL {len(rs)} seeds: ' + ' | '.join(
            f'{c} {k}/{n} ret {ret:7.1f} bumps {b:5.2f}' for c, (k, n, ret, b) in zip(CONDS, cells)))
    if a.latex:
        os.makedirs(os.path.dirname(a.latex) or '.', exist_ok=True)
        with open(a.latex, 'w') as f:
            f.write('\\begin{tabular}{lrrrrrr}\n\\hline\nTraining & \\multicolumn{2}{c}{True cell} & '
                    '\\multicolumn{2}{c}{Belief} & \\multicolumn{2}{c}{Belief, NOISY} \\\\\n'
                    ' & Reached & Bumps & Reached & Bumps & Reached & Bumps \\\\\n\\hline\n')
            for name, cells in rows:
                f.write(name.replace('_', ' ') + ' & ' + ' & '.join(f'{k}/{n} & {b:.2f}' for k, n, _, b in cells)
                        + ' \\\\\n')
            f.write('\\hline\n\\end{tabular}\n')
        print('->', a.latex)


if __name__ == '__main__':
    main()
