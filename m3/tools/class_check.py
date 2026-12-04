# ----- [Step 9] class_check.py: the IR classifier against windows labeled from the video -----
"""How often does the classifier of Step 2 agree with labels taken from the video of a teleop drive?

    python3 tools/replay.py logs/teleop -o logs/replay_teleop          # the WIN lines of the real drive
    python3 tools/class_check.py logs/replay_teleop.log logs/labels.csv

labels.csv has the columns t (s, in the replay's time: the t of the WIN lines), group (L, F or R) and label
(f, l or n for flat, leg, none). Each label is matched with the window closing nearest to t (within 0.5 s);
the agreement and the confusion table are printed per group."""
import argparse
import csv
import json
from collections import Counter


def windows(log):
    out = []
    for line in open(log, errors='replace'):
        if line.startswith('WIN '):
            w = json.loads(line[4:])
            out.append((w['t'], w['c']))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('log')
    ap.add_argument('labels')
    a = ap.parse_args()
    win = windows(a.log)
    conf = {g: Counter() for g in 'LFR'}
    for r in csv.DictReader(open(a.labels)):
        t = float(r['t'])
        tw, c = min(win, key=lambda w: abs(w[0] - t))
        if abs(tw - t) <= 0.5:
            conf[r['group']][(r['label'], c[r['group']])] += 1
    for g, c in conf.items():
        n = sum(c.values())
        ok = sum(v for (lab, got), v in c.items() if lab == got)
        print(f'group {g}: {ok}/{n} windows agree' + (f' ({100 * ok / n:.0f}%)' if n else ''))
        print('    label \\ classifier   f    l    n')
        for lab in 'fln':
            print(f'    {lab:20s}' + ''.join(f'{c[(lab, got)]:5d}' for got in 'fln'))


if __name__ == '__main__':
    main()
