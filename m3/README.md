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

### Step 2. Localization on the known map (done, Neva)

```bash
m3 "python3 provided/examples/corridor.py | tail -1"
# step 40  true x =  8.94  estimate =  8.64  spread = 0.14  ESS = 1911.6     (identical to the handout)
```

Our room model `Room206Filter` on three pieces of evidence, the IR model and the window classes: **all six lines identical
to the handout** (`before [0.458 9.081] 0.328` ... `class [0.305 9.572] 0.29 696`, `[-0.0, 0.115, 0.155, None]`,
`{'L': 2, 'F': 0, 'R': 1} {'L': 1, 'F': 2, 'R': 2}`), see `logs/check/step02.txt`.

One trial with the particles saved every 2 m, and the belief along it (`logs/check/belief_v1_1.png`):

```bash
docker run --rm -e ROS_DOMAIN_ID=12 -v "$PWD:/m3e" air-robotics:create3 /m3e/sim/in_sim.sh room206_v1 7.867 8.882 3.1120 \
    python3 /m3e/trial.py room206_v1 1 /m3e/logs/check/trials.csv --dump-particles /m3e/logs/check/p_v1_1
m3 "python3 tools/belief_check.py logs/check/room206_v1_1.log --route --particles logs/check/p_v1_1 -o logs/check/belief_v1_1.png"
```

216 evidence windows (handout: about 200); STOP in the doorway, stop error 0.077 m. Belief error median 0.12 m, max
0.30 m: it grows in the open lane and the aisle (no IR return) and drops at contacts and at the door check's anchor.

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

### Steps 4-5. The mission in Gazebo: 40 trials per set (done, Neva)

`trials.py` runs the 40 starts of `worlds/starts.csv` (4 worlds x 10), 2 at a time, one container each; about 9 hours
per set on our laptop. `trial.py`'s wall-time limit was raised from 1500 s to 3600 s (see `logs/check/checks.md`).

```bash
nohup python3 trials.py > logs/trials_ref_run.txt 2>&1 &                                       # A: reference
nohup python3 trials.py --out logs/ours_bm/sim_trials.csv -- --bump-memory > logs/trials_bm_run.txt 2>&1 &     # B
nohup python3 trials.py --out logs/ours_final/sim_trials.csv -- --q /m3e/q206_sim.npy --bump-memory --slip-aware \
    > logs/trials_final_run.txt 2>&1 &                                                         # C: final mission
python3 trials.py --skip-done ...                       # rerun only the missing rows after an interruption
m3 "python3 tools/plot_trials.py logs/ours_final/sim_trials.csv -o logs/ours_final/sim_trials.png"
m3 "python3 tools/moves.py logs/moves_sim.csv"           # Gazebo move statistics
m3 "python3 tools/belief_check.py logs/ours_final/room206_v*.log"   # belief calibration
m3 "python3 m3e/qlearn.py --moves logs/moves_sim.csv --tag _sim -o q206_sim.npy"   # retrain on the Gazebo moves
```

| Set | Success (95 % Wilson) | per world v0/v1/v2/v3 | Stop err. | Time | Bumps/trial | Belief error > 2 sd |
|---|---|---|---|---|---|---|
| A: reference | 24/40 (45-74 %) | 10/9/5/0 | 0.06 m | 198 s | 46.0 | 44.0 % |
| B: reference table + `--bump-memory` | 37/40 (80-97 %) | 10/8/10/9 | 0.06 m | 205 s | 13.5 | 8.6 % |
| **C: `q206_sim.npy` + `--bump-memory` + `--slip-aware`** | **38/40 (83-99 %)** | 10/8/10/10 | 0.06 m | 196 s | 8.1 | 4.3 % |

Gazebo moved one cell for a one-cell command in 0.915 of 1095 moves (model 0.97), two cells for a two-cell command
in 0.914 of 824 (model 0.95), and slipped sideways in 0.06 (model 0.01): every value differs by 0.03 or more, so the
table was retrained (`q206_sim.npy`) and the 40 trials were run again with it (set C). **Set C is the mission that
runs on the robot.**

### Step 6. Safety test in simulation (done, Neva)

```bash
docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3e" air-robotics:create3 /m3e/sim/in_sim.sh room206_v0 7.9 8.9 3.1416 \
    python3 /m3e/tools/safety_test.py > logs/check/step06.txt 2>&1
```

5 of 6 PASS (limits: max 0.150 m/s, 0.191 rad/s). "stale: stops within 1 s" fails only because the test measures
wall-clock time while the simulation runs at 0.23x real time (see `logs/check/checks.md`).

Laptop network for the robot (Windows, once): `[wsl2] networkingMode=mirrored` in `%UserProfile%\.wslconfig`,
`wsl --shutdown`, and in an administrator PowerShell
`Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow`.

### Step 8. Package (done, Neva; robot part next)

```bash
m3 "cd /tmp && colcon build --base-paths /m3e --packages-select m3e --build-base /tmp/build --install-base /tmp/install \
    && source /tmp/install/setup.bash && ros2 pkg executables m3e && ros2 run m3e mission --help | head -2"
```

### Steps 7-11. Running the mission on the real Create 3 (room 206)

Follow these steps in order. Do not skip to Step 8: without Steps 3-7 the robot cannot be seen from the laptop, and
without the IR calibration (Step 6) it drives on the simulator's sensor values and gets lost.

**Rules (handout, Step 6):** the instructor or a TA in the room; one person walking beside the robot, ready to lift
it (lifting stops the motors); battery at 80 % or more; the robot signed out and back in. Do not change the code in
the repository; if you test something, keep the outputs and send them to Neva.

**Step 1. Get the code** (Ubuntu terminal, on the laptop)

```bash
cd ~/air_ws/project && git fetch && git checkout milestone3 && git pull
```

**Step 2. Build the simulator image** (once per laptop; it also has the Create 3 message types)

```bash
cd ~/air_ws/project/m3 && docker build -t air-robotics:create3 sim
```

**Step 3. Put the laptop on the robot's network** (once per laptop)

- The laptop and the robot must be on the same Wi-Fi: 2.4 GHz, not a guest network (ask the TA which one).
- Windows with WSL: WSL must use mirrored networking, or the robot's topics never reach it. Write the two lines
  `[wsl2]` and `networkingMode=mirrored` into `C:\Users\<you>\.wslconfig`, then in an **administrator** PowerShell:

```powershell
Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow
wsl --shutdown
```

- Reopen Ubuntu and check: `wslinfo --networking-mode` must print `mirrored`.

**Step 4. Power on the robot**

- Put the robot on its plugged-in dock; wait until the light ring is solid white and it plays its sound.
- Its ROS 2 domain ID and Wi-Fi are set on its web page (hold buttons 1 and 2 for 3 s, join the `Create-XXXX`
  Wi-Fi, open http://192.168.10.1): Application > Configuration: domain ID, RMW `rmw_fastrtps_cpp`; Connect: the
  room's Wi-Fi. Note the domain ID.

**Step 5. Open a terminal that can talk to the robot** (every session; replace `<ID>` with the robot's domain ID)

```bash
docker run -it --rm --net=host -e ROS_DOMAIN_ID=<ID> -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    -v ~/air_ws/project/m3:/m3e -w /m3e air-robotics:create3 bash
source /opt/ros/jazzy/setup.bash
ros2 topic list --no-daemon --spin-time 10      # must list /ir_intensity /odom /hazard_detection /imu /cmd_vel ...
ros2 topic info /cmd_vel                        # Twist -> use stamped:=false below; TwistStamped -> stamped:=true
ros2 topic echo /battery_state --once           # percentage must be 0.8 or more
```

If only `/parameter_events` and `/rosout` appear: wrong domain ID, different Wi-Fi, or WSL not mirrored (Step 3).
If topics appear but `ros2 topic echo /ir_intensity` prints nothing, the robot's firmware is ROS 2 Humble: ask Neva
(the same commands then run in a `ros:humble` container).

**Step 6. Calibrate the IR sensors** (Step 9 of the handout; once per session, before any mission)

For each of the 7 sensors (`side_left left front_left front_center_left front_center_right front_right right`),
facing the wall at 1, 2, ..., 20 cm (tape marks), then the fit and the wall-servo range:

```bash
python3 tools/ir_calib.py record --sensor front_center_left --dist 0.05      # one call per sensor and distance
python3 tools/ir_calib.py record --sensor front_center_left --dist 0.05 --target table_leg
python3 tools/ir_calib.py fit logs/ir_raw.csv -o logs/ir_calib.json
python3 tools/ir_calib.py rref --calib logs/ir_calib.json                    # robot at 0.30 m from a wall on its left
```

Write down the `--r-ref` value it prints.

**Step 7. Undock and check the odometry** (Step 8 of the handout)

```bash
ros2 action send_goal /undock irobot_create_msgs/action/Undock "{}"
python3 tools/odom_check.py drive --distance 1.0     # 3 times; type the distance measured on the tape
python3 tools/odom_check.py turn                     # 3 times
```

**Step 8. Run the mission** (our final version: Gazebo-move table, bump memory, slip-aware filter)

Put the robot on the taped start (x 7.9, y 8.9: beside the cabinet, 1 m from the east wall), facing west.
Terminal 1 records the trial, terminal 2 runs the mission (open terminal 2 with the same `docker run` as Step 5):

```bash
# terminal 1: record (k = trial number)
ros2 bag record -o logs/real_<k> /ir_intensity /hazard_detection /imu /odom /mouse /cmd_vel /m3e/status
# terminal 2: the mission
python3 m3e/mission.py --q q206_sim.npy --bump-memory --slip-aware --calib logs/ir_calib.json --r-ref <Step 6> \
    --ros-args -p use_sim_time:=false -p stamped:=<false or true, Step 5>
```

The robot stops by itself in the doorway (`STOP` on the console). Ctrl-C stops it at any time and sends a zero
command; lifting the robot stops the motors at once. After `STOP` or `TIMEOUT`, Ctrl-C both terminals.

**Step 9. Record the trial** (Step 10 of the handout; after every trial)

Measure with a tape the distance from the robot's center to the middle of the doorway, take a photo of the chairs
from the door, then:

```bash
python3 tools/real_trial.py <k> --stop-err <m> --placement "mark" --photo photos/real_<k>.jpg
```

Repeat Steps 8-9 at least 10 times (trials 1-3 from the mark, the others with a small placement error that you
measure), with a video of every trial.

### Paper

```bash
m3 "python3 paper/make_figures.py"      # paper/figures/team09_qlearn.pdf, team09_sim_paths.pdf
m3 "python3 paper/make_tables.py"       # paper/tables/team09_tab_*.tex and every number quoted in the text
m3 "python3 tools/seed_compare.py -j 2 --latex paper/team09_seed_table.tex"   # the 5-seed comparison
```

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

### Execution: bump memory (`--bump-memory`, Neva)

**Problem.** A fixed table chooses the same action every time it estimates the same cell, so the reference robot hit
the same unmapped chair up to 192 times and never got through the aisle of v3 (0/10).
**Change.** After a side bump the robot holds its line 0.04 m further from that side (at most 0.10 m) for 0.6 m;
after a front bump the cell the blocked action was entering (one cell ahead of s_hat) becomes a found obstacle,
`Room206Nav.update` recomputes D, and a table action entering a found cell is replaced by greedy-on-D (`DECIDE
AVOID`). **Result (A vs B, same 40 starts):** 24/40 -> 37/40, bumps per trial 46.0 -> 13.5.

### Localization: slip-aware motion model (`--slip-aware`, Neva)

**Problem.** The reference belief was overconfident (error > 2 RMS radii in 44 % of samples, 64 % in failed trials),
because the wheels keep turning against an unmapped chair and the odometry counts motion that did not happen.
**Change.** For 1 s after a bump, or while the front IR reads < 0.07 m, each particle moves only k_i of the forward
odometry, with k_i ~ U(0, 1) drawn once per contact; at the start of a contact the particles are scattered by 0.05 m.
**Result:** error > 2 sd in 4.3 % of samples in set C (8.6 % in B, 44.0 % in A), median error 0.11 m.

### Stopping rule

c_F = 200 s (a wrong stop costs a full rerun; our median trial time), c_M = 50 s (going on when already in the
doorway: about two macro-actions and a door check), p* = c_F / (c_F + c_M) = 0.8.
