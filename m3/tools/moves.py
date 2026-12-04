# ----- [Step 5] moves.py: step_p and slip from the logged macro-actions -----
"""Move statistics: the distribution of the cells actually moved for k = 1 and k = 2 (step_p) and the probability
of ending one cell to the side (slip), from logs/moves_sim.csv (written by trial.py) or logs/moves_real.csv (Step 9),
against the values of the training model.

    python3 tools/moves.py logs/moves_sim.csv                 # Gazebo
    python3 tools/moves.py logs/moves_real.csv                # the robot
    python3 tools/moves.py --add logs/moves_real.csv 0 2 0.41 0.03     # Step 9: one taped move (d, k, dx, dy in m)

A move stopped by a bump is left out: the model stops a move at an obstacle itself. Counts of 3 or more cells for
k = 2 (and of 2 or more for k = 1) are kept as such, so step_p can have more outcomes than the model's three."""
import argparse
import csv
import os
import sys
from collections import Counter

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'provided'))
from room206 import Room206Params                                                  # noqa: E402

CELL = 0.2


def stats(path):
    """{'n': {k: moves}, 'step_p': {k: ((cells, p), ...)}, 'slip': p} over the moves without a bump."""
    rows = [r for r in csv.DictReader(open(path)) if r['bump'] in ('0', '')]
    out = dict(n={}, step_p={}, slip=0.0)
    for k in (1, 2):
        c = Counter(int(r['along']) for r in rows if int(r['k_cmd']) == k)
        n = sum(c.values())
        out['n'][k] = n
        out['step_p'][k] = tuple((v, round(c[v] / n, 3)) for v in sorted(c)) if n else Room206Params().step_p[k]
    side = [abs(int(r['across'])) >= 1 for r in rows]
    out['slip'] = round(sum(side) / len(side), 3) if side else Room206Params().slip
    return out


def show(st, name):
    ref = Room206Params()
    for k in (1, 2):
        print(f'{name:7s} k={k}: {st["n"][k]:4d} moves, step_p {st["step_p"][k]}   (model {ref.step_p[k]})')
    print(f'{name:7s} slip {st["slip"]}   (model {ref.slip})')


# ----- [Step 9] moves.py: the taped moves of the robot -----
def add(path, d, k, dx, dy):
    """One move measured with a tape from the mark: dx, dy (m) in the room's frame; along and across in cells."""
    ux, uy = ((1, 0), (0, 1), (-1, 0), (0, -1))[d]
    along = round((dx * ux + dy * uy) / CELL)
    across = round((-dx * uy + dy * ux) / CELL)
    new = not os.path.exists(path)
    with open(path, 'a', newline='') as f:
        w = csv.DictWriter(f, ['world', 'k', 'd', 'k_cmd', 'along', 'across', 'bump'])
        if new:
            w.writeheader()
        w.writerow(dict(world='real', k='', d=d, k_cmd=k, along=along, across=across, bump=0))
    print(f'd={d} k={k}: along {along} cells, across {across} -> {path}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv', nargs='?')
    ap.add_argument('--add', nargs=5, metavar=('CSV', 'D', 'K', 'DX', 'DY'))
    a = ap.parse_args()
    if a.add:
        add(a.add[0], int(a.add[1]), int(a.add[2]), float(a.add[3]), float(a.add[4]))
    else:
        show(stats(a.csv), os.path.basename(a.csv).split('.')[0].replace('moves_', ''))


if __name__ == '__main__':
    main()
