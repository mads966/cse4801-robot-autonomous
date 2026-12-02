# ----- [Step 3] qlearn.py: Q-learning in the grid model of room 206 -----
"""Tabular Q-learning on the provided model of room 206 (provided/room206.py, the training simulator), and the
policy that does not learn (greedy on the cost-to-go D). From src/m3e:

    python3 m3e/qlearn.py                          # 5 seeds x 50 000 episodes -> logs/qlearn_<seed>.csv, q206.npy
    python3 m3e/qlearn.py --episodes 2000 10000 50000 --seeds 1     # success after few and many episodes
    python3 m3e/qlearn.py --moves logs/moves_sim.csv -o q206_sim.npy  # retrain with measured move statistics

Every 1000 episodes, 20 greedy episodes from the marked start give one row of the learning curve (success, return,
bumps, steps). The table of the median seed (by the final greedy return) is saved; the mission loads it."""
import argparse
import csv
import math
import os
import sys
import time

import numpy as np

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(PKG, 'provided'))
from room206 import GridMap, Room206Nav, Room206Params, NOISY, DIRS, doorway                    # noqa: E402, F401

A = Room206Nav.actions          # the 8 macro-actions (d, k): turn to direction d, then move k cells
START = (7.9, 8.9)              # the marked start, facing west (heading index 2)


def start_state(m):
    i, j = m.cell(*START)
    return i, j, 2


def episode_start(model, s0, rng, r=3):
    """A free cell within r cells of the marked start, with a random heading."""
    while True:
        i, j = s0[0] + int(rng.integers(-r, r + 1)), s0[1] + int(rng.integers(-r, r + 1))
        if model.ok[i, j] and not model.goal[i, j]:
            return i, j, int(rng.integers(4))


def greedy(Q):
    return lambda s: int(np.argmax(Q[s]))


def greedy_d(model, s):
    """The policy that does not learn: the action with the lowest cost of the cells it enters, the turn, and the
    cost-to-go D of the cell where it ends (fully observed). Also the mission's fallback in unvisited states."""
    best, bv = None, math.inf
    i, j, h = s
    for a, (d, k) in enumerate(A):
        di, dj = DIRS[d]
        ii, jj, v = i, j, 0.0
        for _ in range(k):
            if not model.ok[ii + di, jj + dj]:
                v = math.inf
                break
            ii, jj = ii + di, jj + dj
            v += model.cost[ii, jj]
            if model.goal[ii, jj]:
                break
        if v == math.inf:
            continue
        v += (0.0 if model.goal[ii, jj] else model.D[ii, jj]) - model.p.r_turn[min((d - h) % 4, (h - d) % 4)]
        if v < bv:
            best, bv = a, v
    return best


def rollout(world, policy, s, rng, max_steps=200):
    """One episode of a policy on the true state: (success, return, bumps, steps)."""
    ret, bumps = 0.0, 0
    for t in range(max_steps):
        s, o, r, done = world.step(s, A[policy(s)], rng)
        ret, bumps = ret + r, bumps + o[0]
        if done:
            return True, ret, bumps, t + 1
    return False, ret, bumps, max_steps


def evaluate(world, policy, s0, n, seed):
    """n greedy episodes from s0: success rate, mean return, bumps and steps per episode."""
    rng = np.random.default_rng(seed)
    R = np.array([rollout(world, policy, s0, rng) for _ in range(n)], dtype=float)
    return dict(success=R[:, 0].mean(), ret=R[:, 1].mean(), bumps=R[:, 2].mean(), steps=R[:, 3].mean())


def perceive(model, s, p_loc, rng):
    """OURS (localization-aware training): the cell the robot believes it is in. With probability p_loc the estimate
    is one cell off; the offset is along the heading (ahead or behind) with probability 0.8, since the filter's
    error comes mostly from the distance actually driven (step_p), and across it with 0.2 (slip, drift). Only cells
    where the robot fits are used. The heading is always right (IMU). p_loc = 0 is the reference (true cell)."""
    if p_loc <= 0.0 or rng.random() >= p_loc:
        return s
    i, j, h = s
    d = (h + (0 if rng.random() < 0.8 else 1) + (2 if rng.random() < 0.5 else 0)) % 4
    di, dj = DIRS[d]
    if model.ok[i + di, j + dj] and not model.goal[i + di, j + dj]:
        return i + di, j + dj, h
    return s


def train(model, episodes, seed, alpha=0.2, gamma=1.0, eps0=0.5, eps1=0.05, max_steps=200, every=1000, log=None,
          p_loc=0.0):
    """Q-learning (Equation 3) with epsilon-greedy behavior, epsilon from eps0 to eps1 over the first 80% of the
    episodes. Q starts at 0, which is optimistic since every step costs: untried actions look best and get tried.
    Every `every` episodes, the greedy policy is evaluated from the marked start (20 episodes) and written to log."""
    rng = np.random.default_rng(seed)
    ny, nx = model.ok.shape
    Q = np.zeros((ny, nx, 4, len(A)))
    s0 = start_state(model.m)
    rows = []
    for e in range(1, episodes + 1):
        eps = eps0 + (eps1 - eps0) * min(1.0, (e - 1) / (0.8 * episodes))
        s = episode_start(model, s0, rng)
        e_s = perceive(model, s, p_loc, rng)                  # OURS: the state the policy sees (s itself if p_loc = 0)
        for _ in range(max_steps):
            a = int(rng.integers(len(A))) if rng.random() < eps else int(np.argmax(Q[e_s]))
            s2, _, r, done = model.step(s, A[a], rng)      # the world moves the TRUE state
            e_s2 = perceive(model, s2, p_loc, rng)
            target = r if done else r + gamma * Q[e_s2].max()       # the target is r alone at the goal
            Q[e_s][a] += alpha * (target - Q[e_s][a])
            s, e_s = s2, e_s2
            if done:
                break
        if e % every == 0 or e == episodes:
            ev = evaluate(model, greedy(Q), s0, 20, seed=10_000 * seed + e)
            rows.append(dict(episode=e, **{k: round(v, 3) for k, v in ev.items()}))
            if log:
                w = csv.DictWriter(log, list(rows[-1]))
                if len(rows) == 1:
                    w.writeheader()
                w.writerow(rows[-1])
                log.flush()
    return Q, rows


def measured_params(path):
    """Room206Params with step_p and slip estimated from a moves CSV (tools/moves.py)."""
    sys.path.insert(0, os.path.join(PKG, 'tools'))
    from moves import stats
    st = stats(path)
    return Room206Params().with_(step_p=st['step_p'], slip=st['slip'])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--episodes', type=int, nargs='+', default=[50_000])
    ap.add_argument('--seeds', type=int, default=5)
    ap.add_argument('--alpha', type=float, default=0.2)
    ap.add_argument('--gamma', type=float, default=1.0)
    ap.add_argument('--moves', help='train with step_p and slip measured in this moves CSV')
    ap.add_argument('--noisy', action='store_true', help='train in the NOISY model')
    ap.add_argument('--p-loc', type=float, default=0.0,
                    help='OURS: probability that the cell the policy sees is one cell off (0 = the reference)')
    ap.add_argument('--tag', default='', help='suffix of the learning-curve CSVs, e.g. _loc (keeps the reference ones)')
    ap.add_argument('--select', choices=('return', 'belief'), default='return',
                    help='which seed\'s table to save: return = the median by greedy return on the true cell (the '
                         'reference); belief = OURS, the most successes and then the fewest bumps when executed on a particle belief, on 30 '
                         'validation episodes that the test of tools/model_test.py does not use')
    ap.add_argument('--map', default=os.path.join(PKG, 'worlds', 'map206_labels.csv'))
    ap.add_argument('-o', '--out', default=os.path.join(PKG, 'q206.npy'))
    ap.add_argument('--logs', default=os.path.join(PKG, 'logs'))
    a = ap.parse_args()
    m = GridMap(a.map)
    p = measured_params(a.moves) if a.moves else NOISY if a.noisy else Room206Params()
    model = Room206Nav(m, doorway(m), p)
    s0 = start_state(m)
    print(f'free cells {int(model.ok.sum())}, D(start) {model.D[s0[0], s0[1]]:.1f}, step_p {p.step_p}, slip {p.slip}, '
          f'p_loc {a.p_loc}')
    os.makedirs(a.logs, exist_ok=True)
    for E in a.episodes:
        tables = []
        for seed in range(a.seeds):
            t0 = time.time()
            name = f'qlearn{a.tag}_{seed}.csv' if len(a.episodes) == 1 else f'qlearn{a.tag}_{E}_{seed}.csv'
            with open(os.path.join(a.logs, name), 'w', newline='') as log:
                Q, rows = train(model, E, seed, a.alpha, a.gamma, log=log, p_loc=a.p_loc)
            ev = evaluate(model, greedy(Q), s0, 50, seed=999)
            tables.append((ev['ret'], seed, Q))
            np.save(os.path.join(a.logs, f'qtable{a.tag}_{seed}.npy'), Q)          # every seed's table, for --select
            print(f'E={E} seed {seed}: {time.time() - t0:.0f} s; 50 greedy episodes from the start: reached '
                  f'{ev["success"] * 50:.0f}/50, return {ev["ret"]:.1f}, bumps {ev["bumps"]:.2f}, '
                  f'steps {ev["steps"]:.1f}', flush=True)
        if a.select == 'belief':                                    # OURS: select by the condition of execution
            sys.path.insert(0, os.path.join(PKG, 'tools'))
            from model_test import on_belief
            scored = []
            for ret, seed, Q in tables:
                R = np.array([on_belief(model, model, greedy(Q), s0, 1000 + k) for k in range(30)], dtype=float)
                print(f'  validation on a belief, seed {seed}: reached {int(R[:, 0].sum())}/30, bumps {R[:, 2].mean():.2f}, '
                      f'return {R[:, 1].mean():.1f}', flush=True)
                scored.append((-R[:, 0].mean(), R[:, 2].mean(), -R[:, 1].mean(), seed, Q))   # success, then bumps
            scored.sort(key=lambda x: x[:4])
            _, bumps, negret, seed, Q = scored[0]
            np.save(a.out, Q)
            print(f'selected seed {seed} (validation on a belief: {bumps:.2f} bumps, return {-negret:.1f}) -> {a.out}')
            return
        tables.sort(key=lambda x: x[0])
        ret, seed, Q = tables[len(tables) // 2]                     # the median seed
    np.save(a.out, Q)
    print(f'median seed {seed} (return {ret:.1f}) -> {a.out}')


if __name__ == '__main__':
    main()
