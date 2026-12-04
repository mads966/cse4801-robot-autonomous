# ----- OURS [paper] make_tables.py: every table and number of our two paper sections, from the logs -----
"""From src/m3e (the m3 folder):

    python3 paper/make_tables.py            # prints the numbers and writes paper/tables/team09_tab_*.tex

team09_tab_model.tex  Table 1: the policies in the grid model (true cell, belief, NOISY), from
                      logs/check/step03.txt (reference table), logs/check/step05.txt (table retrained on the
                      Gazebo move statistics) and logs/check/step03_seeds.txt (all five seeds, reference vs ours)
team09_tab_sim.tex    Table 2: the 40 simulated trials of sets A, B, C, from their sim_trials.csv
team09_tab_real.tex   Table 3: simulated (set C) against real trials, from logs/real_trials.csv (when it exists)
It also prints the other numbers quoted in the text: move statistics, calibration, unvisited decisions."""
import csv
import math
import os
import re
import sys

import numpy as np

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(PKG, 'tools'))
from plot_trials import wilson                                                   # noqa: E402

SETS = [('A: reference', 'logs/sim_trials.csv'), ('B: + bump memory', 'logs/ours_bm/sim_trials.csv'),
        ('C: final mission', 'logs/ours_final/sim_trials.csv')]
MT = re.compile(r'^(Q table|greedy on D)\s+(true cell|belief, NOISY|belief)\s+reached\s+(\d+)/(\d+)\s+return\s+'
                r'([-\d.]+)\s+bumps\s+([\d.]+)')
SEED = re.compile(r'^(\S+)\s+ALL (\d+) seeds: (.*)$')
CELL = re.compile(r'(true cell|belief, NOISY|belief) (\d+)/(\d+) ret\s+([-\d.]+) bumps\s+([\d.]+)')
CONDS = ('true cell', 'belief', 'belief, NOISY')


def p(*parts):
    return os.path.join(PKG, *parts)


def model_test(path):
    """The last complete block of tools/model_test.py output in a log: {(policy, condition): (k, n, ret, bumps)}."""
    if not os.path.exists(path):
        return {}
    blocks, cur = [], {}
    for line in open(path, errors='replace'):
        m = MT.match(line.strip())
        if not m:
            continue
        key = (m.group(1), m.group(2))
        if key in cur:
            blocks.append(cur)
            cur = {}
        cur[key] = (int(m.group(3)), int(m.group(4)), float(m.group(5)), float(m.group(6)))
        if len(cur) == 6:
            blocks.append(cur)
            cur = {}
    full = [b for b in blocks if len(b) == 6]
    return full[-1] if full else {}


def seeds(path):
    """The ALL lines of tools/seed_compare.py: {name: {condition: (k, n, ret, bumps)}}."""
    out = {}
    if not os.path.exists(path):
        return out
    for line in open(path, errors='replace'):
        m = SEED.match(line.strip())
        if m:
            out[m.group(1)] = {c.group(1): (int(c.group(2)), int(c.group(3)), float(c.group(4)), float(c.group(5)))
                               for c in CELL.finditer(m.group(3))}
    return out


def cell(v):
    return f'{v[0]}/{v[1]}, {v[3]:.2f}' if v else '--'


def table_model():
    ref = model_test(p('logs', 'check', 'step03.txt'))
    sim = model_test(p('logs', 'check', 'step05.txt'))
    sd = seeds(p('logs', 'check', 'step03_seeds.txt'))
    rows = [('Q table (reference)', [ref.get(('Q table', c)) for c in CONDS]),
            ('Greedy on $D$', [ref.get(('greedy on D', c)) for c in CONDS]),
            ('Q table (Gazebo moves)', [sim.get(('Q table', c)) for c in CONDS])]
    srows = [('5 seeds, reference', [sd.get('reference', {}).get(c) for c in CONDS]),
             ('5 seeds, $p_{\\mathrm{loc}}=0.3$', [sd.get('ours_p0.3', {}).get(c) for c in CONDS])]
    t = ['\\begin{tabular}{lccc}', '\\hline', 'Policy & True cell & Belief & Belief, NOISY \\\\', '\\hline']
    t += [f'{n} & ' + ' & '.join(cell(v) for v in vs) + ' \\\\' for n, vs in rows]
    t += ['\\hline'] + [f'{n} & ' + ' & '.join(cell(v) for v in vs) + ' \\\\' for n, vs in srows] + ['\\hline',
                                                                                                    '\\end{tabular}']
    print('Table 1 (grid model): episodes reaching the door, bumps per episode')
    for n, vs in rows + srows:
        print(f'  {n:34s} ' + ' | '.join(cell(v) for v in vs) + '   returns: ' +
              ', '.join(f'{v[2]:.1f}' if v else '--' for v in vs))
    return '\n'.join(t)


def trials(path):
    r = list(csv.DictReader(open(path)))
    ok = [x for x in r if x['success'] == '1']
    lo, hi = wilson(len(ok), len(r))
    num = lambda rows, f: [float(x[f]) for x in rows if x.get(f) not in ('', None, 'nan')]   # noqa: E731
    return dict(n=len(r), k=len(ok), lo=lo, hi=hi,
                err=np.median(num(ok, 'stop_err')) if ok else math.nan, t=np.median(num(ok, 't')) if ok else math.nan,
                bumps=np.mean(num(r, 'bumps')) if r else math.nan,
                unvisited=int(sum(num(r, 'unvisited'))), per_world={w: (sum(x['success'] == '1' for x in r
                                                                         if x['world'] == w),
                                                                     sum(x['world'] == w for x in r))
                                                                 for w in sorted({x['world'] for x in r})})


def table_sim():
    t = ['\\begin{tabular}{lcccc}', '\\hline', 'Set & Success (95\\% CI) & Stop err. & Time & Bumps \\\\', '\\hline']
    print('Table 2 (40 simulated trials per set)')
    for name, path in SETS:
        if not os.path.exists(p(path)):
            print(f'  {name}: missing {path}')
            continue
        s = trials(p(path))
        t.append(f'{name} & {s["k"]}/{s["n"]} ({100 * s["lo"]:.0f}--{100 * s["hi"]:.0f}\\%) & {s["err"]:.2f}\\,m & '
                 f'{s["t"]:.0f}\\,s & {s["bumps"]:.1f} \\\\')
        print(f'  {name:18s} {s["k"]}/{s["n"]} ({100 * s["lo"]:.0f}-{100 * s["hi"]:.0f}%)  stop err {s["err"]:.2f} m  '
              f'time {s["t"]:.0f} s  bumps {s["bumps"]:.1f}  unvisited {s["unvisited"]}  per world ' +
              ' '.join(f'{w.replace("room206_", "")} {a}/{b}' for w, (a, b) in s['per_world'].items()))
    t += ['\\hline', '\\end{tabular}']
    return '\n'.join(t)


def table_real():
    real = p('logs', 'real_trials.csv')
    if not os.path.exists(real):
        print('Table 3: no logs/real_trials.csv yet (Step 10)')
        return None
    s, r = trials(p(SETS[2][1])), trials(real)
    t = ['\\begin{tabular}{lcccc}', '\\hline', ' & Success (95\\% CI) & Stop err. & Time & Bumps \\\\', '\\hline']
    for name, m in (('Simulated (C)', s), ('Real Create 3', r)):
        t.append(f'{name} & {m["k"]}/{m["n"]} ({100 * m["lo"]:.0f}--{100 * m["hi"]:.0f}\\%) & {m["err"]:.2f}\\,m & '
                 f'{m["t"]:.0f}\\,s & {m["bumps"]:.1f} \\\\')
        print(f'  {name:14s} {m["k"]}/{m["n"]} ({100 * m["lo"]:.0f}-{100 * m["hi"]:.0f}%)  stop err {m["err"]:.2f} m  '
              f'time {m["t"]:.0f} s  bumps {m["bumps"]:.1f}')
    t += ['\\hline', '\\end{tabular}']
    return '\n'.join(t)


def other_numbers():
    """Move statistics and calibration quoted in the text, re-computed from the logs."""
    import glob
    from moves import stats
    from belief_check import samples
    print('Move statistics (Gazebo) and belief calibration per set')
    for name, path in SETS:
        d = os.path.dirname(p(path))
        mv = os.path.join(d, 'moves_sim.csv')
        if os.path.exists(mv):
            st = stats(mv)
            print(f'  {name:18s} moves k=1 {st["n"][1]} {st["step_p"][1]}  k=2 {st["n"][2]} {st["step_p"][2]}  '
                  f'slip {st["slip"]}')
        logs = [f for f in glob.glob(os.path.join(d, 'room206_v*.log'))]
        s = [samples(f) for f in logs]
        s = np.vstack([x for x in s if len(x)]) if any(len(x) for x in s) else np.zeros((0, 3))
        if len(s):
            print(f'  {name:18s} belief: median error {np.median(s[:, 1]):.3f} m, error > 2 sd in '
                  f'{100 * (s[:, 1] > 2 * s[:, 2]).mean():.1f}% of {len(s)} samples')


def main():
    out = p('paper', 'tables')
    os.makedirs(out, exist_ok=True)
    for name, tex in (('team09_tab_model.tex', table_model()), ('team09_tab_sim.tex', table_sim()),
                      ('team09_tab_real.tex', table_real())):
        if tex:
            open(os.path.join(out, name), 'w').write(tex + '\n')
            print('->', os.path.join('paper', 'tables', name))
    other_numbers()


if __name__ == '__main__':
    main()
