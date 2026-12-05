# Check record, Milestone 3E

One entry per check: the step, the date, our numbers next to the handout's, and the reason for every difference.
The raw output of every check is in `logs/check/stepNN*.txt`; the plots it wrote are next to it.
Machine: Neva's laptop, Windows 11 (build 26300) + WSL 2 (Ubuntu, WSL 2.6.3), Docker, 14 cores, 7.6 GB for WSL,
Intel graphics (no GPU used).

## Step 0. Site survey (2026-12-04, Ivan Marriott's tape measurements; to be completed on site)

`python3 tools/site_diff.py worlds/site.yaml worlds/site_measured.yaml` (`step00.txt`)

| Key | site.yaml | measured | difference |
|---|---|---|---|
| room.W | 8.900 m | 8.839 m (348 in) | -0.061 |
| room.L | 11.100 m | 6.960 m (274 in) | -4.140, flagged: not credible as a tape error; to be re-measured wall to wall on site |
| door.width | 0.900 m | 0.889 m (35 in) | -0.011 |
| table.sx | 1.800 m (nominal) | 1.524 m (60 in) | -0.276, flagged: site.yaml says the length fits the block |
| table.sy | 0.600 m | 0.610 m (24 in) | +0.010 |

The sheet measures most positions between objects (desk corner to whiteboard wall, table corner to table corner)
rather than from the SW corner of the room, so the door, row, aisle and cabinet positions could not be compared
with site.yaml; they are to be measured from the SW corner in the robot session.

## Step 1. The simulated Create 3 (2026-12-01, Neva)

| Check | Handout | Ours | Difference and reason |
|---|---|---|---|
| image `air-robotics:create3` built from `sim/Dockerfile` | builds | builds (`step01_build.txt`) | none |
| six topics | `/cmd_vel /hazard_detection /imu /ir_intensity /odom /sim_ground_truth_pose` | the same six | none |
| IR readings, robot 0.1 m from the west wall | sides 15; front_left 75-80, front_center_left 145-151, front_center_right 72-78 | sides 15; 83, 145, 74 | front_left 3 above the range: the IR has 3 % noise and the handout says the values vary from run to run |
| true position | (0.27, 4.90) | (0.269, 4.900) | none |
| `/ir_intensity`, `/imu` rate | about 45 Hz | 15.8 Hz, 16.3 Hz (`step01.txt`) | Gazebo's real-time factor is 0.22-0.25 on our laptop (`step01_speed.txt`), against about 0.8 in the handout: the 11 IR and cliff ray sensors are rendered on the CPU through Xvfb. Passing the Intel GPU into the container (`--device /dev/dxg`, Mesa d3d12) crashed the laptop (`step01_gpu.txt`, partial), so we run CPU only. Every trial takes 3-4 times longer in wall time; simulated time, and therefore every measure, is unaffected |
| GUI: drive into a table leg | `BUMP` detections on `/hazard_detection` | `type: 1`, `bump_front_left` (`step01_bump.txt`, `img/step01_bump.png`); start view `img/step01_gazebo_start.png` | none; real-time factor with the window open 0.12 (CPU rendering) |

## Step 2. Localization on the known map (2026-12-01 and 2026-12-02, Neva)

| Check | Handout | Ours | Difference and reason |
|---|---|---|---|
| `corridor.py` (the library alone) | step 40 true x 8.94, estimate 8.64, spread 0.14, ESS 1911.6 | identical | none |
| our `Room206Filter` on three pieces of evidence | before [0.458 9.081] 0.328; range [0.358 9.066] 0.308; moved [0.358 9.566] 0.309; class [0.305 9.572] 0.29 696 | identical | none |
| IR model and window classes | [-0.0, 0.115, 0.155, None]; {'L': 2, 'F': 0, 'R': 1} {'L': 1, 'F': 2, 'R': 2} | identical | none |
| one trial with particles (`room206_v1`, start 1) | about 200 evidence windows | 216 | none |
| belief error along that trial | median 0.08-0.10 m, max 0.21-0.23 m | median 0.120 m, max 0.30 m; error > 2 sd in 0 % (`belief_v1_1.png`) | larger: the error grows to 0.30 m over the first 70 s (open eastern lane and aisle, no IR return) and drops to 0.02-0.05 m after the bumps in the aisle and the door check's anchor |
| calibration over all 40 trials | about 2 % | reference 44.0 % (median error 0.193 m); successful trials 18.9 %, failed 64.3 % (`step05.txt`) | overconfident during contacts with unmapped chairs: the wheels turn, the robot does not. Our slip-aware motion model brings it to 4.3 % (set C, `step05_setC.txt`) |

Changes to the provided files, with reasons:
- `trial.py`: wall-time limit of a trial 1500 s -> 3600 s. At our real-time factor of 0.23, 1500 s of wall time is only about 345 s of simulated time, less than the mission's own 600 s timeout. Trials still stuck after 3600 s end as `NO_RESULT` (a failure).
- `m3e/mission.py`, `decide()`: with `--one-move` the reference never counted the decision, so `STOP one move` never fired and the move would repeat; we count it (`# OURS`). Needed in Step 9.

## Step 3. Q-learning in the model (2026-12-01 and 2026-12-04, Neva)

| Check | Handout | Ours | Difference and reason |
|---|---|---|---|
| greedy episodes reaching the door after 2 000 / 10 000 / 50 000 episodes | 0/50, 25/50, 50/50 | 0/50, 25/50, 50/50 | none |
| 5 seeds x 50 000 | every seed climbs from 0 to 1 between about 10 000 and 40 000 episodes | every seed 50/50; all climb between 10 000 and 12 000 (`logs/qlearn.png`) | none |
| model test, Q table: true cell / belief / NOISY | 30/30, -23.1, 0 bumps / 30/30, 1.4 bumps / 26/30, 14.1 bumps | identical (`step03.txt`) | none |
| model test, greedy on D | 30/30, -24.0, 0.13 / 30/30, 0.9 / 27/30, 7.8 | identical | none |
| ours: localization-aware training, 5 seeds (`tools/seed_compare.py`) | - | belief: 147/150, 2.10 bumps against 146/150, 3.19 for the reference training; NOISY 128/150, 11.23 against 137/150, 9.67 (`step03_seeds.txt`) | our improvement; mixed result, reported |
| ours: selecting the seed by a belief validation (`--select belief`) | - | the seed best on 30 validation episodes was not best on the 30 test episodes (`step03_select.txt`) | negative result, reported |

## Step 4. Execution (2026-12-02, Neva)

| Check | Handout | Ours | Difference and reason |
|---|---|---|---|
| decisions in unvisited states | 0 in the reference | 0 (reference), 2 (set B), 0 (set C) over 40 trials each | none |
| DECIDE / MOVE / BUMP / DOORCHECK / ANCHOR / STOP lines | present | present (`logs/check/room206_v1_1.log`) | the Gazebo window was not used for this check (CPU rendering at 0.12x real time); the logged trial replaces it |

## Step 5. Simulated trials (2026-12-02 to 2026-12-04, Neva)

| Set | Success (95 % Wilson) | Stop err. | Time | Bumps/trial | Unvisited |
|---|---|---|---|---|---|
| A: reference (`logs/sim_trials.csv`) | 24/40 (45-74 %): v0 10, v1 9, v2 5, v3 0 | 0.06 m | 198 s | 46.0 | 0 |
| B: reference table + bump memory (`logs/ours_bm/`) | 37/40 (80-97 %): 10, 8, 10, 9 | 0.06 m | 205 s | 13.5 | 2 |
| C: final (Gazebo-move table + bump memory + slip-aware) (`logs/ours_final/`) | 38/40 (83-99 %): 10, 8, 10, 10 | 0.06 m | 196 s | 8.1 | 0 |

- At least 70 % (28/40) required before the robot: the reference fails (24/40); sets B and C pass.
- Move statistics in Gazebo (set A): k = 1 moved 0/1/2 cells 0.058/0.915/0.026 of 1095 moves, k = 2 moved 1/2/3 cells 0.051/0.914/0.035 of 824 moves, slip 0.06; against 0.015/0.97/0.015, 0.025/0.95/0.025 and 0.01 in the model. Every probability differs by 0.03 or more, so the table was retrained (`q206_sim.npy`) and the 40 trials rerun with it (set C). Sets B and C give the same statistics.
- The 16 failures of A, 3 of B and 2 of C are explained in the paper's results section from their logs (`step05_setB.txt`, `step05_setC.txt`).
- A first run of set C was void: the job that starts it had been launched three times, so six simulations ran at once on 7.6 GB and none moved; it was stopped, deleted and rerun alone.
- The trials ran 2 at a time; WSL was restarted once by Windows during set B (05:35); the missing trials were rerun with `--skip-done`.

## Step 6. Safety test in simulation (2026-12-04, Neva)

`tools/safety_test.py` (`step06.txt`):

| Check | Handout | Ours | Difference and reason |
|---|---|---|---|
| stale: stops within 1 s | PASS | FAIL | the test times the stop in wall-clock seconds, while the mission's 0.5 s stale limit runs on simulated time; at our real-time factor of 0.23, 0.5 s of simulated time is about 2.2 s of wall time. The robot does stop and stays stopped (next line). On the robot, simulated and wall time are the same |
| stale: stays stopped | PASS | PASS | none |
| stale: drives on after the sensor returns | PASS | PASS | none |
| Ctrl-C: last command is zero | PASS | PASS | none |
| Ctrl-C: robot stops within 1 s | PASS | PASS | none |
| limits | max \|v\| = 0.150, max \|w\| = 1.000 (179 commands) | max \|v\| = 0.150, max \|w\| = 0.191 (103 commands) | none: our run turned less before the test ended |

Laptop network (Step 6a, Windows side): WSL switched to mirrored networking (`.wslconfig`, `wslinfo --networking-mode` = mirrored, WSL on the Wi-Fi at 192.168.1.123) and inbound traffic to WSL allowed (`Set-NetFirewallHyperVVMSetting ... -DefaultInboundAction Allow`). The talker/listener check is done against the robot in room 206.

## Step 8. Package and build (2026-12-04, Neva)

| Check | Handout | Ours | Difference and reason |
|---|---|---|---|
| `colcon build --packages-select m3e` | builds | `Summary: 1 package finished` (`step08.txt`) | none |
| `ros2 pkg executables m3e` | `m3e mission` | `m3e mission` | none |
| `ros2 run m3e mission --help` | usage line | `usage: mission [-h] [--map MAP] [--q Q] ...` | none |
| `tools/ir_calib.py selftest` (Step 9, no robot) | selftest PASS | selftest PASS | none |

Change: `setup.py` installs every table (`q206*.npy`) instead of only `q206.npy`, so that the robot can run the final mission's `q206_sim.npy`.

## Step 7. Network and ROS 2 connection to the real Create 3 (2026-12-05, Madison, robot in the lab)

Laptop: Madison's, Windows 11 (build 26200) + WSL 2 (Ubuntu 24.04), Docker; the mission's image `air-robotics:create3`
(ROS 2 Jazzy), run with `--net=host --ipc=host`. Step 6a on this laptop: mirrored networking and the Hyper-V inbound
rule, talker/listener between two containers (`step06a_laptop_madison.txt`). Robot: firmware I.0.0.FastDDS (ROS 2 Iron,
irobot_create_msgs 2.1.0, message files identical to Jazzy's 3.0.0), domain ID 0, RMW `rmw_fastrtps_cpp`. Network: the
laptop on the robot's own access point `Create-88FA` (laptop 192.168.10.2, robot 192.168.10.1). Raw output: `step07.txt`.

| Check | Handout | Ours | Difference and reason |
|---|---|---|---|
| `ros2 topic list` | about 25 topics | 27, among them `/cmd_vel /hazard_detection /imu /ir_intensity /mouse /odom /wheel_vels /battery_state` | none |
| `ros2 topic info /cmd_vel` | Twist (Humble) or TwistStamped (newer) | `geometry_msgs/msg/Twist` on Iron firmware | the mission runs on the robot with `-p stamped:=false` |
| `/ir_intensity` rate | about 62 Hz | 62.4 Hz | none |
| `/odom` rate | about 20 Hz | 19.7 Hz | none |
| `/imu` rate | not given | 11.3 Hz (20 s), 33 Hz in a 10 s bag | best-effort messages are probably dropped on the robot's 54 Mbit/s access point (802.11g); still enough for the mission's heading. To compare in room 206 on the class network |
| `/battery_state` | percentage | 1.00 (web server); 0.2 Hz | none |
| `/hazard_detection` | BUMP detections when the bumper is pressed | off the dock: BUMP, CLIFF and STALL while the bumper was pressed and the robot lifted; type hashes of the robot's publisher and our subscriber equal | the real robot publishes only while a hazard is active (the simulation also sends empty messages); the mission's `on_hazard` uses only the detections, so nothing changes. On the dock no bump reached the laptop |
| a bag of the trial topics | every topic with messages | 15 s bag (`step07_bagtest/`): /ir_intensity 589, /imu 317, /mouse 296, /odom 191, /battery_state 2, /cmd_vel and /hazard_detection 0 | the robot did not move and nothing touched it |
| two laptops on the robot at once | - | topics listed, no message delivered to either (13:37) | probably more traffic than the robot and its access point can carry; with one laptop everything arrived. One laptop at a time |

## Steps 8 (robot part), 9, 10, 11

To be added after the robot session in room 206.
