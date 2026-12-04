# Check record, Milestone 3E

One entry per check: the step, the date, our numbers next to the handout's, and the reason for every difference.
The raw output of every check is in `logs/check/stepNN*.txt`; the plots it wrote are next to it.
Machine: Neva's laptop, Windows 11 + WSL 2 (Ubuntu), Docker, 14 cores, 7.6 GB for WSL, Intel graphics (no GPU used).

## Step 1. The simulated Create 3 (2026-12-01, Neva)

| Check | Handout | Ours | Difference and reason |
|---|---|---|---|
| image `air-robotics:create3` built from `sim/Dockerfile` | builds | builds (`step01_build.txt`) | none |
| six topics | `/cmd_vel /hazard_detection /imu /ir_intensity /odom /sim_ground_truth_pose` | the same six | none |
| IR readings, robot 0.1 m from the west wall | sides 15; front_left 75-80, front_center_left 145-151, front_center_right 72-78 | sides 15; 83, 145, 74 | front_left 3 above the range: the IR has 3 % noise and the handout says the values vary from run to run |
| true position | (0.27, 4.90) | (0.269, 4.900) | none |
| `/ir_intensity`, `/imu` rate | about 45 Hz | 15.8 Hz, 16.3 Hz (`step01.txt`) | Gazebo's real-time factor is 0.22-0.25 on our laptop (`step01_speed.txt`), against about 0.8 in the handout: the 11 IR and cliff ray sensors are rendered on the CPU through Xvfb. Passing the Intel GPU into the container (`--device /dev/dxg`, Mesa d3d12) crashed the laptop (`step01_gpu.txt`, partial), so we run CPU only. Consequence: every trial takes 3-4 times longer in wall time; simulated time, and therefore every measure, is unaffected |
| GUI: drive into a table leg | `BUMP` detections on `/hazard_detection` | `type: 1`, `bump_front_left` (`step01_bump.txt`, `img/step01_bump.png`); start view `img/step01_gazebo_start.png` | none; real-time factor with the window open 0.12 (CPU rendering) |

## Step 2. Localization on the known map (2026-12-01 and 2026-12-02, Neva)

| Check | Handout | Ours | Difference and reason |
|---|---|---|---|
| `corridor.py` (the library alone) | step 40 true x 8.94, estimate 8.64, spread 0.14, ESS 1911.6 | identical | none |
| our `Room206Filter` on three pieces of evidence | before [0.458 9.081] 0.328; range [0.358 9.066] 0.308; moved [0.358 9.566] 0.309; class [0.305 9.572] 0.29 696 | identical | none |
| IR model and window classes | [-0.0, 0.115, 0.155, None]; {'L': 2, 'F': 0, 'R': 1} {'L': 1, 'F': 2, 'R': 2} | identical | none |
| one trial with particles (`room206_v1`, start 1) | about 200 evidence windows | 216 | none (one more 0.1 m window per 0.1 m of the longer route) |
| belief error along that trial | median 0.08-0.10 m, max 0.21-0.23 m | median 0.120 m, 90th percentile 0.219 m, max 0.30 m; error > 2 sd in 0 % (`belief_v1_1.png`) | larger than the reference: the error grows to 0.30 m over the first 70 s (the open eastern lane and the aisle, no IR return) and drops to 0.02-0.05 m after the bumps in the aisle (t = 71 s) and the door check's anchor (t = 202 s). 0 % over 2 sd: the belief is wider than the drift (safe). To be confirmed over all 40 trials (calibration) |
| trial outcome | (not given) | STOP door, stop error 0.077 m, 208.8 s, 69 decisions, 0 unvisited, 16 bumps (12 on one unmapped chair beside the west wall), 933 s wall time | the repeated bumps motivate our bump memory (Step 4) |

Changes to the provided files, with reasons:
- `trial.py`: wall-time limit of a trial 1500 s -> 3600 s. At our real-time factor of 0.23, 1500 s of wall time is only about 345 s of simulated time, less than the mission's own 600 s timeout.
- `m3e/mission.py`, `decide()`: with `--one-move` the reference never counted the decision, so `STOP one move` never fired and the move would repeat; we count it (line marked `# OURS`). Needed in Step 9.

## Step 3. Q-learning in the model (2026-12-01, Neva)

| Check | Handout | Ours | Difference and reason |
|---|---|---|---|
| greedy episodes reaching the door after 2 000 / 10 000 / 50 000 episodes | 0/50, 25/50, 50/50 | 0/50, 25/50, 50/50 | none |
| 5 seeds x 50 000 | every seed climbs from 0 to 1 between about 10 000 and 40 000 episodes | every seed 50/50 (return -22.0 to -26.9, bumps 0-0.04); all climb between 10 000 and 12 000 (`logs/qlearn.png`) | none |
| model test, Q table: true cell / belief / NOISY | 30/30, -23.1, 0 bumps / 30/30, 1.4 bumps / 26/30, 14.1 bumps | identical (`step03.txt`) | none |
| model test, greedy on D | 30/30, -24.0, 0.13 / 30/30, 0.9 / 27/30, 7.8 | identical | none |

Our improvement (localization-aware training, `--p-loc 0.3`) and the table selection (`--select belief`, a negative
result): `step03_loc.txt`, `step03_select.txt`; the 5-seed comparison: `tools/seed_compare.py` (see `m3/README.md`).

## Step 5. Simulated trials (started 2026-12-02, Neva)

Reference table `q206.npy`, 40 trials, 2 at a time, about 22 min wall time per pair (`logs/trials_ref_run.txt`,
`logs/sim_trials.csv`). Results: to be added.
