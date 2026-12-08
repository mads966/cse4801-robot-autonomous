#!/usr/bin/env python3
"""The numbers of the real-trial table (paper Table team09:tab:real) from the mission's console logs.

Each real trial's console output was saved with `... 2>&1 | tee logs/real_<k>.txt`. For each log this prints
the trial time, the bump events, the sensor waits (0.5 s watchdog), the time the estimate stood still,
the share of evidence windows in which all three IR groups saw nothing, the belief spread at the start and
at the end, and the last estimate (or the STOP line).

    python3 tools/real_logs.py logs/real_*.txt
"""
import re
import sys

T = re.compile(r'\[\s*([\d.]+)\]')
EST = re.compile(r'\[\s*([\d.]+)\] (?:\(\d, \d\)|None) est=\(([\d.-]+),([\d.-]+),[\d.-]+\).*sd=([\d.]+)')


def summary(path):
    lines = [l for l in open(path) if T.match(l)]
    if not lines:
        return None
    est = [(float(m[1]), float(m[2]), float(m[3]), float(m[4])) for m in map(EST.match, lines) if m]
    feats = [l for l in lines if "feat={'L'" in l]
    none = sum("'L': 'n', 'F': 'n', 'R': 'n'" in l for l in feats)
    still = sum(b[0] - a[0] for a, b in zip(est, est[1:])
                if abs(a[1] - b[1]) < 0.005 and abs(a[2] - b[2]) < 0.005)
    stop = next((l.split('] ', 1)[1].strip() for l in lines if '] STOP' in l or '] TIMEOUT' in l), None)
    return dict(t=float(T.match(lines[-1])[1]),
                bumps=sum('] BUMP' in l for l in lines),
                ir_contacts=sum('] CONTACT' in l for l in lines),
                waits=sum('] WAIT' in l for l in lines),
                still=still,
                none=100.0 * none / max(1, len(feats)),
                sd=(est[0][3], max(e[3] for e in est), est[-1][3]) if est else None,
                last=(est[-1][1], est[-1][2]) if est else None,
                end=stop or 'no STOP (stopped by hand)')


def main(paths):
    print(f"{'log':22s} {'t(s)':>6s} {'bumps':>5s} {'IRc':>4s} {'waits':>5s} {'still':>6s} "
          f"{'none%':>6s} {'sd start/max/end':>18s}  last estimate / end")
    for p in paths:
        s = summary(p)
        if s is None:
            print(f'{p:22s} empty log')
            continue
        sd = '/'.join(f'{v:.2f}' for v in s['sd']) if s['sd'] else '-'
        last = f"({s['last'][0]:.2f}, {s['last'][1]:.2f})" if s['last'] else '-'
        print(f"{p:22s} {s['t']:6.0f} {s['bumps']:5d} {s['ir_contacts']:4d} {s['waits']:5d} {s['still']:6.0f} "
              f"{s['none']:6.0f} {sd:>18s}  {last}  {s['end']}")


if __name__ == '__main__':
    main(sys.argv[1:] or sys.exit(__doc__))
