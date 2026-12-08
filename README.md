# Milestone 3E: Learn to Reach the Door of Room 206 with a Create 3 by Q-Learning

**Team 09:** Neva Ildem, Ivan Marriott, Madison Sujanani · **Version:** 3E · **Branch:** `milestone3` · **Folder:** `m3/`

Our Create 3 only "sees" with its bumper and its 7 short-range IR sensors (about 0.2 m). It starts at the marked
spot at the front of room 206 and has to stop in the door at the opposite corner. It does not plan: it follows a
**Q-table learned in the provided grid model of the room**, and it reads that table at the cell estimated by a
**particle filter**. We tested it in the official Create 3 Gazebo simulation (3 sets of 40 trials) and then on the
real robot in room 206.

Since the reference code is given in the handout, only what we added to it is graded. Every change of ours is marked
`# OURS` in the code and described in [Our improvements](#our-improvements), always measured against the reference on
the same trials.

## Results at a glance

| | Result |
|---|---|
| Q-learning, 5 seeds x 50 000 episodes | every seed reaches the door in 50/50 greedy episodes |
| Simulation, reference mission (set A) | 24/40 trials in the door (Wilson 95 %: 45-74 %), 46.0 bumps per trial |
| Simulation, **our final mission** (set C) | **38/40 (83-99 %)**, 8.1 bumps per trial, belief error > 2 sd in 4.3 % of samples (reference 44.0 %) |
| Real robot, 6 logged trials | 0/6 in the door; best run (trial 6) drove the whole route with 0 bumps and stopped about 1 m from the door |

---

## Contents

1. [Who did what](#1-who-did-what)
2. [What is in `m3/`](#2-what-is-in-m3)
3. [Setup (once)](#3-setup-once)
4. [Simulation phase: Steps 0-5](#4-simulation-phase-steps-0-5)
5. [Real-robot phase: Steps 6-11](#5-real-robot-phase-steps-6-11)
6. [Our improvements](#our-improvements)
7. [Paper: every table and number](#7-paper-every-table-and-number)
8. [Deliverables checklist](#8-deliverables-checklist)

---

## 1. Who did what

- **Neva Ildem:** simulator setup and checks (Step 1), the mission node `m3e/mission.py` with the particle filter
  (Step 2), Q-learning and the model tests (Step 3), the three sets of 40 simulated trials and the Gazebo move
  statistics (Steps 4-5), our improvements (localization-aware training, bump memory, slip-aware motion model),
  the safety test (Step 6), the package (Step 8), the first real-robot session (trials 1-5), the paper sections,
  figures and tables.
- **Ivan Marriott:** the site survey numbers (Step 0), the 1 m odometry check (Step 8), the `--odom-scale` and
  `--front-stop` options and the clearer sensor-watchdog messages in `mission.py`, and the second real-robot session
  (trial 6, plus a classroom demonstration).
- **Madison Sujanani:** the first robot connection check (Step 7, `logs/check/step07.txt`).

---

## 2. What is in `m3/`

```
m3/                         the ROS 2 package m3e (the handout calls this folder src/m3e)
  provided/                 PROVIDED, unchanged: particle_filter.py, pomcp.py, room206.py, examples/
  worlds/                   PROVIDED: room206_v0..v3.sdf, the map, site.yaml, starts.csv; OURS: site_measured.yaml
  sim/                      PROVIDED, unchanged: Dockerfile, in_sim.sh, sim_c3.launch.py, ir_vector_sim.py
  trial.py, trials.py       PROVIDED: one headless simulated trial / all 40 (wall-time limit raised, see checks.md)
  m3e/mission.py            the mission node: handout parts 1-4 + our changes (# OURS)
  m3e/qlearn.py             Q-learning: handout code + our localization-aware training (# OURS)
  package.xml, setup.py, setup.cfg   the ROS 2 package (ros2 run m3e mission)
  tools/                    the check and analysis tools of every step, plus ours (seed_compare.py,
                            animate_trial.py, real_logs.py)
  q206.npy                  reference table (median seed); q206_loc.npy, q206_sel.npy, q206_locsel.npy: our
                            variants; q206_sim.npy: retrained on the Gazebo moves (the table of the final mission)
  logs/                     learning curves, the simulated trial sets, the real-trial logs, videos
  logs/check/               the check record: one stepNN.txt per step, the plots, and checks.md
  img/                      screenshots
  paper/                    our two LaTeX sections, check.tex, figures, tables and the scripts that make them
```

---

## 3. Setup (once)

We ran everything from the Ubuntu (WSL 2) terminal with Docker. The simulator image is the course image plus
iRobot's official Create 3 simulation:

```bash
cd ~/air_ws/project/m3
docker build -t air-robotics:create3 sim
```

We added this shortcut to `~/.bashrc`, so that `m3 "<command>"` runs a command inside the image, in `m3/`, with
ROS sourced:

```bash
m3() { docker run --rm -i -e ROS_DOMAIN_ID=11 -v ~/air_ws/project/m3:/m3e -w /m3e air-robotics:create3 bash -c "source /opt/ros/jazzy/setup.bash && $*"; }
```

> **Note on speed.** Passing the GPU into the container (`--device /dev/dxg`) crashed the laptop, so we run on the
> CPU only. The IR rays are then rendered on the CPU and the simulation runs at about 0.23x real time (handout:
> about 0.8x). Each set of 40 trials took about 9 hours, so we ran them headless overnight.

---

## 4. Simulation phase: Steps 0-5

Every check appends its output to `logs/check/stepNN.txt`, and `logs/check/checks.md` has one entry per check with
our numbers next to the handout's and the reason for every difference.

### Step 0. Provided files and site survey

The provided zip is unpacked in `m3/`. The site survey (tape measurements of room 206) is in
`worlds/site_measured.yaml` and is compared with the worlds by:

```bash
m3 "python3 tools/site_diff.py worlds/site.yaml worlds/site_measured.yaml 2>&1 | tee -a logs/check/step00.txt"
```

The width (8.84 m vs 8.9 m) and the door width (0.89 m vs 0.9 m) match within one map cell; the tables are
1.52 m x 0.61 m (site.yaml: 1.8 m nominal length). The measured room length (6.96 m vs 11.1 m) is flagged: it does
not fit the room and should be measured again. The positions of the door, rows, aisle and cabinet from the SW corner
were not measured.

### Step 1. The simulated Create 3

```bash
ros2 launch sim/sim_c3.launch.py world:=room206_v0 x:=7.9 y:=8.9 yaw:=3.1416 gui:=true   # with a display
docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3e" air-robotics:create3 /m3e/sim/in_sim.sh room206_v0 0.27 4.9 3.1416 bash -c '
ros2 topic list | grep -E "^/(cmd_vel|hazard_detection|imu|ir_intensity|odom|sim_ground_truth_pose)$"
ros2 topic echo /ir_intensity --once | grep -E "frame_id|value"
timeout 8 ros2 topic hz /ir_intensity | grep "average rate" | tail -1
timeout 8 ros2 topic hz /imu | grep "average rate" | tail -1
ros2 topic echo /sim_ground_truth_pose --once --field pose.pose.position' 2>&1 | tee -a logs/check/step01.txt
```

| Check | Handout | Ours |
|---|---|---|
| the six topics | all six | all six |
| IR: sides / front_left / front_center_left / front_center_right | 15 / 75-80 / 145-151 / 72-78 | 15 / 83 / 145 / 74 |
| true position | (0.27, 4.90) | (0.269, 4.900) |
| /ir_intensity and /imu rate | about 45 Hz | 15.8 and 16.3 Hz (0.23x real time, CPU rendering) |

Teleop into a table leg gave a `BUMP` on `bump_front_left` (`img/step01_bump.png`, `logs/check/step01_bump.txt`).

### Step 2. Localization on the known map

```bash
m3 "python3 provided/examples/corridor.py | tail -1"     # identical to the handout
docker run --rm -e ROS_DOMAIN_ID=12 -v "$PWD:/m3e" air-robotics:create3 /m3e/sim/in_sim.sh room206_v1 7.867 8.882 3.1120 \
    python3 /m3e/trial.py room206_v1 1 /m3e/logs/check/trials.csv --dump-particles /m3e/logs/check/p_v1_1
m3 "python3 tools/belief_check.py logs/check/room206_v1_1.log --route --particles logs/check/p_v1_1 -o logs/check/belief_v1_1.png"
m3 "python3 tools/belief_check.py logs/ours_final/room206_v*.log"     # calibration over all 40 trials
```

Our room model `Room206Filter` gives the six handout lines exactly (`logs/check/step02.txt`). In the check trial:
216 evidence windows, STOP in the door with 0.077 m error, belief error median 0.12 m and max 0.30 m. The error grows
in the open lane and the aisle, where no IR sensor sees anything, and drops at contacts and at the door check.

### Step 3. Q-learning in the model

```bash
m3 "python3 m3e/qlearn.py --episodes 2000 10000 50000 --seeds 1 -o logs/q_E.npy"   # 0, 25, 50 of 50 (= handout)
m3 "python3 m3e/qlearn.py"                                                         # 5 seeds -> q206.npy
m3 "python3 tools/model_test.py --latex paper/model_table.tex"                     # table vs greedy-on-D
m3 "python3 tools/seed_compare.py -j 2 --latex paper/team09_seed_table.tex"       # all 5 seeds
```

Every seed reaches the door in 50/50 and all learning curves jump from 0 to 1 between 10 000 and 12 000 episodes
(`logs/qlearn.png`, paper Figure 1). The model test is identical to the handout:

| Policy | true cell | on a belief | on a belief, NOISY |
|---|---|---|---|
| Q table (`q206.npy`) | 30/30, 0 bumps | 30/30, 1.40 bumps | 26/30, 14.10 bumps |
| greedy on D | 30/30, 0.13 bumps | 30/30, 0.90 bumps | 27/30, 7.80 bumps |

### Step 4. Execution and stopping

```bash
ros2 launch sim/sim_c3.launch.py world:=room206_v2 x:=7.9 y:=8.9 yaw:=3.1416 gui:=true
python3 m3e/mission.py --debug-gt --ros-args -p use_sim_time:=true
ros2 topic echo /m3e/status --field data
grep -c 'DECIDE UNVISITED' logs/check/room206_v1_1.log      # 0
```

The node reads `argmax Q[s_hat]` at the estimated cell, uses greedy-on-D in unvisited states (and logs and counts
them), holds 0.13 m from a mapped wall (wall servo), backs off after a bump, and stops when P(doorway) >= p*.
**Stopping costs:** c_F = 200 s (a wrong stop costs a full rerun, our median trial time) and c_M = 50 s (going on
when already in the door: about two macro-actions and a door check), so p* = c_F / (c_F + c_M) = 0.8.

### Step 5. Simulated trials and move statistics

```bash
nohup python3 trials.py > logs/trials_ref_run.txt 2>&1 &                                   # A: reference
nohup python3 trials.py --out logs/ours_bm/sim_trials.csv -- --bump-memory > logs/trials_bm_run.txt 2>&1 &   # B
nohup python3 trials.py --out logs/ours_final/sim_trials.csv -- --q /m3e/q206_sim.npy --bump-memory --slip-aware \
    > logs/trials_final_run.txt 2>&1 &                                                     # C: final mission
python3 trials.py --skip-done ...                                     # rerun only missing rows after an interruption
m3 "python3 tools/plot_trials.py logs/ours_final/sim_trials.csv -o logs/ours_final/sim_trials.png"
m3 "python3 tools/moves.py logs/moves_sim.csv"                                         # Gazebo move statistics
m3 "python3 m3e/qlearn.py --moves logs/moves_sim.csv --tag _sim -o q206_sim.npy"      # retrain on them
```

| Set | Success (Wilson 95 %) | v0/v1/v2/v3 | Stop err. | Time | Bumps | Error > 2 sd |
|---|---|---|---|---|---|---|
| A: reference | 24/40 (45-74 %) | 10/9/5/0 | 0.06 m | 198 s | 46.0 | 44.0 % |
| B: reference table + `--bump-memory` | 37/40 (80-97 %) | 10/8/10/9 | 0.06 m | 205 s | 13.5 | 8.6 % |
| **C: `q206_sim.npy` + `--bump-memory` + `--slip-aware`** | **38/40 (83-99 %)** | 10/8/10/10 | 0.06 m | 196 s | 8.1 | 4.3 % |

**Move statistics.** Gazebo moved one cell for a one-cell command in 0.915 of 1095 moves (model 0.97), two cells for
a two-cell command in 0.914 of 824 (model 0.95), and slipped one cell sideways in 0.06 (model 0.01). Every value
differs by 0.03 or more, so we retrained the table (`q206_sim.npy`) and ran set C with it.

**Failures.** All 16 failures of A are the same loop on an unmapped chair (up to 192 bumps). B failed 3 times (a
squeeze between wall and chair, a belief lagging 0.5 m near the door, a loop in barely trained cells). C failed twice
(v1 starts 4 and 6), in a two-cell AVOID/Q loop beside a chair at the west wall. Each one is explained from its log in
the paper and in `checks.md`. A full simulated trial with the particles is in `logs/video/sim_trial_v3_0.mp4`
(made with `tools/animate_trial.py`).

---

## 5. Real-robot phase: Steps 6-11

### Step 6. Safety test and laptop network

```bash
docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3e" air-robotics:create3 /m3e/sim/in_sim.sh room206_v0 7.9 8.9 3.1416 \
    python3 /m3e/tools/safety_test.py > logs/check/step06.txt 2>&1
```

5 of 6 PASS (limits 0.150 m/s and 0.191 rad/s). The "stale: stops within 1 s" line fails only because the test uses
wall-clock time while the simulation runs at 0.23x real time (explained in `checks.md`).

Windows laptop network (once): `[wsl2]` and `networkingMode=mirrored` in `%UserProfile%\.wslconfig`, `wsl --shutdown`,
then in an administrator PowerShell:
`Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow`.

### Step 7. Connecting to the robot (what actually worked)

Our robot runs firmware **I.0.0 (ROS 2 Iron, Fast DDS), domain ID 2, no namespace**, and `/cmd_vel` is a plain
`Twist` (so the mission needs `-p stamped:=false`). The room's network was not available, so we used the robot's own
access point:

1. Hold the two small buttons for about 10 s until the light ring turns blue. The robot is now the Wi-Fi `Create-XXXX`.
2. Connect the laptop to it. In Windows Wi-Fi settings, set that network to **Private**, and forget the guest networks
   so that Windows does not jump back to them (no internet on the robot's network is normal).
3. Open a terminal that can talk to the robot:

```bash
cd ~/air_ws/project/m3 && docker run -it --rm --net=host -e ROS_DOMAIN_ID=2 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    -v ~/air_ws/project/m3:/m3e -w /m3e air-robotics:create3 bash
export ROS_STATIC_PEERS=192.168.10.1           # helps discovery on the robot's access point
ros2 topic list --no-daemon --spin-time 10 | wc -l         # about 27 = connected; 2 = not connected
ros2 topic list -t --no-daemon --spin-time 10 | grep cmd_vel   # Twist -> stamped:=false
timeout 60 ros2 topic echo --no-daemon --once --qos-reliability best_effort /battery_state sensor_msgs/msg/BatteryState --field percentage
```

Tips from our session: the `ros2` daemon kept hanging, so always add `--no-daemon`; with `ros2 topic echo`, also give
the message type and `--qos-reliability best_effort`. If the count drops back to 2, check that Windows did not switch
to another Wi-Fi; if it still fails, restart the robot's application from http://192.168.10.1 (Application >
Configuration > Restart application), or restart WSL (`wsl --shutdown`).

### Step 8. Package, first motion and odometry

```bash
m3 "cd /tmp && colcon build --base-paths /m3e --packages-select m3e --build-base /tmp/build --install-base /tmp/install \
    && source /tmp/install/setup.bash && ros2 pkg executables m3e && ros2 run m3e mission --help | head -2"
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=0.5    # on the robot
python3 tools/odom_check.py drive --distance 1.0          # type the tape distance at the prompt
python3 tools/odom_check.py turn
```

The package builds and `ros2 run m3e mission` works. Teleop drives the robot. **Odometry check**
(`logs/odom_check.csv`): for a commanded 1.0 m drive the tape gave 1.118 m, `/odom` 1.007 m and `/mouse` 1.006 m, so
the robot under-reports distance by **11 %**. We have one drive; the turn check was not recorded.

### Step 9. IR calibration and real move statistics (not completed)

```bash
python3 tools/ir_calib.py record --sensor front_center_left --dist 0.05
python3 tools/ir_calib.py fit logs/ir_raw.csv -o logs/ir_calib.json
python3 tools/ir_calib.py rref --calib logs/ir_calib.json
python3 m3e/mission.py --one-move 0 2 --ros-args -p use_sim_time:=false -p stamped:=false
python3 tools/moves.py --add logs/moves_real.csv 0 2 0.41 0.03
```

We could not finish this step. A first attempt gave a flat 7-9 counts for `side_left` at every distance from 2 to
20 cm, which we could not resolve in the session, and the robot had no dock, so the battery and time went to the
trials. All real trials therefore used the simulator's IR model, and the real move statistics were not measured.

### Step 10. Real trials

Robot on the taped start (7.9, 8.9: beside the cabinet, 1 m from the east wall), facing west. Each trial's console
output is saved to `logs/real_<k>.txt`:

```bash
# trials 1-5: the final mission, code unchanged
python3 -u m3e/mission.py --q q206_sim.npy --bump-memory --slip-aware \
    --ros-args -p use_sim_time:=false -p stamped:=false 2>&1 | tee logs/real_<k>.txt
# trial 6 (second session): with the odometry scale and front-stop options added after session 1
python3 m3e/mission.py --q q206_sim.npy --bump-memory --slip-aware --timeout 600 \
    --ros-args -p use_sim_time:=false -p stamped:=false --odom-scale 1.68 --front-stop 0.18
```

The table numbers come from the logs with:

```bash
python3 tools/real_logs.py logs/real_*.txt
```

| k | Outcome | Time | Bumps | Waits | Still | Last estimate |
|---|---|---|---|---|---|---|
| 1 | two-cell loop, stopped by hand | 240 s | - | - | - | (6.90, 7.08) (screen photo only) |
| 2 | stuck in the aisle | 259 s | 4 | 36 | 170 s | (6.94, 4.93) |
| 3 | stuck on a chair near the start | 99 s | 5 | 17 | 53 s | (7.14, 8.21) |
| 4 | stuck in the aisle | 125 s | 3 | 22 | 42 s | (6.32, 5.04) |
| 5 | stuck in the aisle | 126 s | 2 | 17 | 68 s | (7.25, 5.24) |
| 6 | STOP with P(doorway) = 1.0, about 1 m from the door (video) | 225 s | 0 | 20 | 76 s | (-0.09, 10.59) |

**0/6 in the door (Wilson 95 %: 0-39 %).** "Waits" are the times the 0.5 s watchdog stopped the robot because no IR
or odometry arrived (Wi-Fi drops); "Still" is the time the estimate did not move although a motion was commanded.
Trials 2, 4 and 5 drove the same route as in simulation (west, south about 3.8 m, west into the aisle) but, with the
11 % odometry shortfall, ended up past the aisle's center among the chair and table legs. Trial 6 drove the whole
route with no bump and stopped believing it was in the door, but the video shows it about 1 m away: its IR saw
nothing in 98 % of the windows, and its belief narrowed to 0.03 m only because the map's walls clipped the particles,
not because of real evidence. In a later classroom demonstration with the same settings the robot again finished the
route and stopped about 1.2 m (4 ft) from the door (not logged). Trial 6 and the demonstration used changed code, so
they are reported separately from trials 1-5.

**Videos:** `logs/video/real_second_session_3x.mp4` (trial 6, 3x speed); the videos of trials 1-5 are linked in the
Canvas submission. **Missing:** we did not record bags, so `tools/real_trial.py`, `tools/replay.py` and the real
trajectory figure could not be made, and we have 6 logged trials instead of the 10 the handout asks for.

### Step 11. Simulation versus reality

| | Model | Gazebo | Robot |
|---|---|---|---|
| one-cell command moves one cell | 0.97 | 0.915 | not measured |
| two-cell command moves two cells | 0.95 | 0.914 | not measured |
| slip one cell sideways | 0.01 | 0.06 | not measured |
| distance from odometry vs tape | - | - | 11 % short |
| success | - | 38/40 (83-99 %) | 0/6 (0-39 %) |

The four causes we found in the logs (details in the paper): **odometry** (11 % short, so long straight moves
overshoot; the hand-tuned 1.68 of trial 6 overcorrects), **perception** (without a calibration, all three IR groups
saw nothing in 31-98 % of the windows, so the filter could not correct the odometry), **the room** (chairs pushed
into the aisle and thin legs that the simulated chairs do not have), and **the link** (the robot's access point
dropped often enough to trigger the watchdog 17-36 times per trial). The route itself transfers: trial 6 and the
demonstration followed it from start to end. What is missing is localization near the goal: the measured odometry
scale and a calibrated IR model.

---

## Our improvements

Each one is a command-line option of the mission or of `qlearn.py`; with every option off, the code behaves exactly
like the reference (the Step 2 check numbers are unchanged).

### Q-learning: localization-aware training (`--p-loc`)

**Problem.** The table is learned on the true cell but executed on the filter's estimate, which is sometimes one cell
off, so a move that is safe from the true cell can bump from its neighbor.
**Change.** With `--p-loc p`, during training the policy sees, with probability p, a cell one cell off (along the
heading with probability 0.8, across it with 0.2). The world still moves the true state; the update uses the
perceived cells: `Q[s~][a] += alpha (r + gamma max Q[s~'] - Q[s~][a])`.

```bash
m3 "python3 m3e/qlearn.py --p-loc 0.3 --tag _loc -o q206_loc.npy"
m3 "python3 tools/model_test.py --q q206_loc.npy --latex paper/model_table_loc.tex"
```

| Training (5 seeds, 30 episodes each) | true cell | on a belief | on a belief, NOISY |
|---|---|---|---|
| reference (p = 0) | 150/150, 0.01 bumps | 146/150, 3.19 bumps | 137/150, 9.67 bumps |
| ours, p = 0.3 | 150/150, 0 bumps | 147/150, **2.10 bumps** | 128/150, 11.23 bumps |

On a belief (the condition it targets) the bumps drop by about a third at the same success; the price is longer
routes on the true cell (return -30.5 vs -23.9) and no gain in NOISY, whose bumps come from failed moves.

**Negative result: choosing the seed on a belief (`--select belief`).** The seed that looked best on 30 validation
episodes was not the best on the 30 test episodes (4.77 and 4.20 bumps on a belief for the two selected tables), so 30
episodes cannot rank the tables. We report it and did not use it.

### Execution: bump memory (`--bump-memory`)

**Problem.** A fixed table picks the same action every time it estimates the same cell, so the reference hit the
same unmapped chair up to 192 times and never got through the aisle of v3 (0/10).
**Change.** After a side bump the robot holds its line 0.04 m further from that side (at most 0.10 m) for 0.6 m. After
a front bump, the cell the blocked action was entering becomes a found obstacle, D is recomputed
(`Room206Nav.update`), and a table action into a found cell is replaced by greedy-on-D (`DECIDE AVOID`).
**Result (A vs B, same 40 starts):** 24/40 -> 37/40, bumps per trial 46.0 -> 13.5.

### Localization: slip-aware motion model (`--slip-aware`)

**Problem.** The reference belief was overconfident (error > 2 RMS radii in 44 % of the samples), because the wheels
keep turning against an unmapped chair and the odometry counts motion that did not happen.
**Change.** For 1 s after a bump, or while the front IR reads under 0.07 m, each particle moves only k_i of the
forward odometry, with k_i ~ U(0, 1) drawn once per contact; at the start of a contact the particles are scattered by
0.05 m.
**Result:** error > 2 sd in 4.3 % of the samples in set C (8.6 % in B, 44.0 % in A), median error 0.11 m.

### Retrained on the Gazebo move statistics (`q206_sim.npy`)

Required by Step 5 since every measured value differed by 0.03 or more (see the Step 5 table); used in set C and on
the robot.

### Real robot: odometry scale and front stop (`--odom-scale`, `--front-stop`)

Added after the first real session. `--odom-scale` multiplies the `/odom` distance (the measured tape/odom ratio is
1.11); `--front-stop` sets the front IR range that counts as a contact (reference 0.07 m). The sensor watchdog also
logs which stream went silent and when it comes back (`WAIT ... ir 0.4s odom 0.5s`, `RESUME`). Used in trial 6 with
a hand-tuned 1.68 and 0.18 m (see Step 10).

---

## 7. Paper: every table and number

Our two sections are `paper/team09_model.tex` and `paper/team09_results.tex`, with `paper/team09.bib`, the figures in
`paper/figures/team09_*.pdf`, and `paper/check.tex` (the AAAI template with only a title, our two sections and the
bibliography). `paper/check.pdf` shows that both sections fit in 2 pages.

```bash
m3 "python3 paper/make_figures.py"     # figures/team09_qlearn.pdf (Figure 1), figures/team09_sim_paths.pdf (Figure 2)
m3 "python3 paper/make_tables.py"      # the model table, the simulated-trials table, and the numbers in the text
m3 "python3 tools/seed_compare.py -j 2 --latex paper/team09_seed_table.tex"   # the 5-seed rows of the model table
python3 tools/real_logs.py logs/real_*.txt     # the real-trials table and the IR/belief numbers of the robot
pdflatex check && bibtex check && pdflatex check && pdflatex check             # in paper/
```

---

## 8. Deliverables checklist

| Handout item | Where | Status |
|---|---|---|
| README with the launch command of every step, sim and robot | this file | done |
| `site_measured.yaml` | `worlds/` | done (room length to re-measure) |
| training script, `q206.npy`, learning curves | `m3e/qlearn.py`, `q206*.npy`, `logs/qlearn_*.csv`, `logs/qlearn.png` | done |
| simulated logs, `sim_trials.csv`, Gazebo move statistics | `logs/`, `logs/ours_bm/`, `logs/ours_final/`, `logs/moves_sim.csv` | done (3 sets of 40) |
| real move statistics, IR calibration data | `logs/moves_real.csv`, `logs/ir_raw.csv`, `logs/ir_calib.json` | not done (Step 9) |
| paper sections, `.bib`, figures, `check.tex` and its PDF | `paper/` | done |
| real trials: logs, table, videos | `logs/real_*.txt`, `tools/real_logs.py`, `logs/video/`, Canvas links | 6 logged trials, no bags |
| commands for every table and number | Section 7 | done |
| check record | `logs/check/stepNN.txt`, `logs/check/checks.md` | Steps 0-8 |
| demo video (3-5 min) | link in the Canvas submission | see submission |
