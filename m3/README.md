# Milestone 3E: Learn to Reach the Door of Room 206 with a Create 3 by Q-Learning

**Team:** Neva Ildem, Madison Sujanani, Ivan Marriott · **Version:** 3E · **Due:** Monday Dec 7, 11:59 pm · **Branch:** `milestone3`

A Create 3 that senses only by touch (bumper) and short-range infrared (about 0.2 m) starts at the marked spot at the
front of classroom 206 and must stop in the door, at the opposite corner. It follows a **policy learned by Q-learning**
in the provided grid model of the room, executed on the cell estimated by a **particle filter**: first in the official
Create 3 Gazebo simulation (40 trials), then on the real robot in room 206 (10+ trials).

The rubric grades **only what we add to the reference code** (an improvement or an alternative, measured against the
reference on the same trials). Every change of ours is marked `# OURS` in the code and listed in
[Our improvements](#our-improvements).

---

## 1. Neva's part

Steps 1-5 and the Q-learning improvement are Neva Ildem's work: the simulator setup and its checks (Step 1), the
mission node `m3e/mission.py` with the particle filter (Step 2), the Q-learning `m3e/qlearn.py`, its improvement and
the model tests (Step 3), and the simulated trials (Steps 4-5).

---

## 2. What is in `m3/`

```
m3/                         the ROS 2 package m3e (colcon finds it here; the handout calls it src/m3e)
  provided/                 PROVIDED, unchanged: particle_filter.py, pomcp.py, room206.py (the grid model), examples/
  worlds/                   PROVIDED, unchanged: room206_v0..v3.sdf, map206_labels.csv, site.yaml, starts.csv
  sim/                      PROVIDED, unchanged: Dockerfile, in_sim.sh, sim_c3.launch.py, ir_vector_sim.py
  trial.py, trials.py       PROVIDED: one headless simulated trial / all 40
  m3e/mission.py            the mission node: handout parts 1-4 + our changes (# OURS)
  m3e/qlearn.py             Q-learning: handout code + our localization-aware training and table selection (# OURS)
  tools/                    the check and analysis tools of each step
  q206.npy                  the reference Q-table (median seed); q206_loc.npy etc.: our tables
  logs/                     learning curves, trial logs; logs/check/ = the check record (one stepNN.txt per step)
  img/                      screenshots
  paper/                    our two LaTeX sections and their tables
```

---

## 3. Setup (once)

We run everything in the Ubuntu terminal (WSL) with Docker. The simulator image is the course image
`air-robotics:jazzy` plus iRobot's official Create 3 simulation:

```bash
cd ~/air_ws/project/m3
docker build -t air-robotics:create3 sim
```

Add this shortcut to `~/.bashrc`; `m3 "<command>"` runs a command inside the image, in `m3/`, with ROS sourced:

```bash
m3() { docker run --rm -i -e ROS_DOMAIN_ID=11 -v ~/air_ws/project/m3:/m3e -w /m3e air-robotics:create3 bash -c "source /opt/ros/jazzy/setup.bash && $*"; }
```

> **Do not pass the GPU into the container** (`--device /dev/dxg`): on Neva's laptop (Intel graphics, WSL 2) it
> crashed the whole machine. Without a GPU the IR and cliff ray sensors are rendered on the CPU and the simulation
> runs at about **0.23x real time** (0.12x with the Gazebo window open), against about 0.8x in the handout. Every
> trial therefore takes about 3-4 times longer; run the 40 trials headless, overnight.

---

## 4. The steps, the commands and the results so far

Every check appends its output to `logs/check/stepNN.txt` (the check record of the Deliverables).

### Step 1. The simulated Create 3 (done, Neva)

```bash
cd ~/air_ws/project/m3
docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3e" air-robotics:create3 /m3e/sim/in_sim.sh room206_v0 0.27 4.9 3.1416 bash -c '
ros2 topic list | grep -E "^/(cmd_vel|hazard_detection|imu|ir_intensity|odom|sim_ground_truth_pose)$"
ros2 topic echo /ir_intensity --once | grep -E "frame_id|value"
timeout 8 ros2 topic hz /ir_intensity | grep "average rate" | tail -1
timeout 8 ros2 topic hz /imu | grep "average rate" | tail -1
ros2 topic echo /sim_ground_truth_pose --once --field pose.pose.position' 2>&1 | tee -a logs/check/step01.txt
```

| Check | Handout | Ours |
|---|---|---|
| six topics | all six | all six |
| IR: sides / front_left / front_center_left / front_center_right | 15 / 75-80 / 145-151 / 72-78 | 15 / 83 / 145 / 74 |
| true position | (0.27, 4.90) | (0.269, 4.900) |
| /ir_intensity and /imu rate | about 45 Hz | 15.8 and 16.3 Hz: real-time factor 0.22-0.25 (CPU rendering, see Setup) |

GUI check (Gazebo window, CPU only): `room206_v0` with the robot at the start (`img/step01_gazebo_start.png`);
teleop into a table leg gave `BUMP` (`type: 1`) on `bump_front_left` (`img/step01_bump.png`, `logs/check/step01_bump.txt`).

### Step 2. Localization on the known map (code and checks done, Neva; trial check next)

```bash
m3 "python3 provided/examples/corridor.py | tail -1"
# step 40  true x =  8.94  estimate =  8.64  spread = 0.14  ESS = 1911.6     (identical to the handout)
```

Our room model `Room206Filter` on three pieces of evidence, the IR model and the window classes: **all six lines identical
to the handout** (`before [0.458 9.081] 0.328` ... `class [0.305 9.572] 0.29 696`, `[-0.0, 0.115, 0.155, None]`,
`{'L': 2, 'F': 0, 'R': 1} {'L': 1, 'F': 2, 'R': 2}`), see `logs/check/step02.txt`.

### Step 3. Q-learning in the model (done, Neva)

```bash
m3 "python3 m3e/qlearn.py --episodes 2000 10000 50000 --seeds 1 -o logs/q_E.npy"   # few vs many episodes
m3 "python3 m3e/qlearn.py"                                                         # 5 seeds x 50 000 -> q206.npy
m3 "python3 tools/model_test.py --latex paper/model_table.tex"                     # table vs greedy-on-D
```

| Episodes | 2 000 | 10 000 | 50 000 |
|---|---|---|---|
| greedy episodes reaching the door (of 50) | 0 (handout 0) | 25 (handout 25) | 50 (handout 50) |

5 seeds x 50 000 episodes: every seed reaches the door in 50/50 (return -22.0 to -26.9, 0-0.04 bumps); all learning
curves jump from 0 to 1 between 10 000 and 12 000 episodes (`logs/qlearn.png`). Median seed 0 -> `q206.npy`.

Model test (30 episodes each; **identical to the handout**):

| Policy | true cell | on a belief | on a belief, NOISY world |
|---|---|---|---|
| Q table (`q206.npy`) | 30/30, return -23.1, 0 bumps | 30/30, return -62.3, 1.40 bumps | 26/30, return -437.9, 14.10 bumps |
| greedy on D | 30/30, return -24.0, 0.13 bumps | 30/30, return -46.5, 0.90 bumps | 27/30, return -249.7, 7.80 bumps |

---

## Our improvements

### Q-learning: localization-aware training (`--p-loc`, Neva)

**Problem.** The reference table is learned on the **true** cell but executed on the particle filter's **estimate**,
which is sometimes one cell off (certainty equivalence). A move that is safe from the true cell can bump from its
neighbor.

**Change.** With `--p-loc p`, during training the policy sees, with probability p, a cell one cell off: along the heading
with probability 0.8 (the filter's error comes mostly from the distance actually driven, `step_p`), across it with 0.2
(slip, drift). The world still moves the true state; the Q update uses the perceived cells:
`Q[s~][a] += alpha (r + gamma max Q[s~'] - Q[s~][a])`. The table thus learns the value of acting on an estimate.
`--p-loc 0` is exactly the reference.

```bash
m3 "python3 m3e/qlearn.py --p-loc 0.3 --tag _loc -o q206_loc.npy"
m3 "python3 tools/model_test.py --q q206_loc.npy --latex paper/model_table_loc.tex"
```

**Result over 5 seeds** (30 test episodes per seed and condition, mean over the seeds):

| Training | true cell | on a belief | on a belief, NOISY |
|---|---|---|---|
| reference (p = 0) | 150/150, return -23.9, 0.01 bumps | 146/150, **3.19 bumps** | 137/150, 9.67 bumps |
| ours, p = 0.15 | 150/150, return -28.7, 0 bumps | 145/150, 2.19 bumps | 131/150, 9.55 bumps |
| ours, p = 0.3 | 150/150, return -30.5, 0 bumps | 147/150, **2.10 bumps** | 128/150, 11.23 bumps |

On a belief, the condition it targets, bumps drop by about a third at the same success; the price is longer, more
cautious routes on the true cell, and no gain in the NOISY world (whose bumps come from failed moves, not from the
estimate). The single median-seed table `q206_loc.npy` (seed 0) was worse on a belief than the reference's
(2.63 vs 1.40 bumps): the tables differ a lot from seed to seed.

### Q-learning: choosing the table by its execution on a belief (`--select belief`, Neva) - negative result

The reference saves the median seed by its return **on the true cell**. We tried selecting the seed by its success and
bumps **on a belief** (the condition of execution), on 30 validation episodes separate from the test episodes:

| Table | validation on a belief | test on a belief | test, NOISY |
|---|---|---|---|
| `q206_sel.npy` (reference training, seed 1) | 30/30, 0.93 bumps | 29/30, 4.77 bumps | 25/30, 18.13 bumps |
| `q206_locsel.npy` (p = 0.3, seed 1) | 30/30, 0.80 bumps | 29/30, 4.20 bumps | 27/30, 11.60 bumps |

The seed that looked best on 30 validation episodes was not best on the 30 test episodes: the bump count of one table
varies more between two sets of 30 episodes than between tables, so 30 episodes cannot rank them. Kept as a measured
negative result.

---
