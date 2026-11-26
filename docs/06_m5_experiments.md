# 06 — M5: controlled experiments

All tables come from `scripts/analyze_m5.py`, which writes them to `results/reports/m5_tables.md`.
The plots are `results/plots/m5_test_{B,C,D,E}.png`.

## Method

- **Frozen baseline.** Every experiment changes exactly one variable from this configuration:
  - World `worlds/tugbot_warehouse_m1.sdf`, start pose world (3, −3, 0).
  - Map `maps/courier_map.yaml`.
  - Route `config/waypoints.yaml`: 6 goals, ≈ 52 m.
  - `config/nav2_params.yaml`: NavFn, Regulated Pure Pursuit at 0.3 m/s, and AMCL on the omni
    scan.
  - No added odometry noise and no extra obstacles.
- **Reference trials.** The baseline numbers are the 10 trials of the M4 gate set
  (`data/raw/m4_gate`).
- **Trials:**
  - Each trial is a complete 6-goal mission in a freshly started simulator.
  - Three or four trials ran in parallel, each in its own Gazebo partition and ROS domain
    (`scripts/run_experiment.py`).
  - There are 10 trials per configuration. For odometry noise, the trial number is the noise seed.
- **Metrics,** per trial, against Gazebo ground truth (`/model/tugbot/pose`):
  - Success, as defined in docs/05.
  - Mission time, in simulated seconds.
  - **Path tracking error:** the mean distance from the true position to the global plan of the
    active goal.
  - **Final pose error:** the localization estimate against the truth, at the end of the mission.
  - **Final goal error:** the true distance to the last goal.
  - Recovery events.
  - Minimum body clearance and collisions.
- **Statistics:** mean ± sample standard deviation over 10 trials. Mission time uses successful
  trials only.
- **Harness failures:**
  - 3 of the 60 matrix trials produced no result: the mission node never received `/clock`
    (docs/05).
  - They were re-run with the same id and seed into `data/raw/m5_reruns/`, and all three
    succeeded.
  - The tables mark them in the "Re-run" column. Counted without the re-runs, the first-run
    success rates are B_speed_0.2 9/10, D_noise_low 9/10 and D_noise_high 9/10.
  - None of the failures was a navigation failure.

## Test A: P, PI and PID wheel-speed control

| Controller | Gains | n | RMSE (% of cmd) | Steady RMSE (%) | Overshoot (%) | Settling 2 % (s) |
|---|---|---|---|---|---|---|
| none (feedforward only, step) | — | 3 | 10.99 ± 0.15 | 0.00 | 0.00 | 0.18 |
| P | kp 0.5 | 3 | 1.38 ± 0.00 | 0.00 | 2.22 | 0.32 |
| **PI (selected)** | kp 0.5, ki 1.0 | 3 | **1.30 ± 0.00** | 0.07 | 3.05 | 0.32 |
| PID | kp 0.5, ki 0.5, kd 0.01 | 3 | 5.06 ± 0.00 | 4.82 | 6.67 | not settled |

- **Where the data comes from.** These are the M2 tuning runs (docs/03), reused as test A. They
  are a wheel-speed loop on the real robot model, not a full mission.
- **Why 3 runs, not 10.**
  - The loop runs in a deterministic physics simulation with no injected noise. The three
    repetitions agree to within 0.01 % RMSE.
  - More repetitions would only measure scheduling jitter. This is the one place where fewer than
    10 trials is justified.
- **Interpretation:**
  - With a ramp reference, a P term alone removes most of the error of the bare feedforward. The
    feedforward's error comes from the actuator's acceleration limit, 1.73 m/s² at the rim.
  - The I term removes the small steady offset, at the cost of a little more overshoot.
  - Even a small D term (kd 0.01) amplifies the quantised speed measurement into a sustained
    oscillation.
- **Windup** (docs/03): with anti-windup the overshoot is 3.95 %, against 9.75 % without it.
  Settling takes 0.74 s against 3.94 s.

## Test B: maximum linear speed

| Speed limit (m/s) | n | Re-run | Success | Mission time (s) | Tracking err (m) | Final pose err (m) | Final goal err (m) | Min clearance (m) |
|---|---|---|---|---|---|---|---|---|
| 0.2 | 10 | 1 | 10/10 | 281.4 ± 3.1 | 0.075 ± 0.004 | 0.133 ± 0.048 | 0.143 ± 0.031 | 0.252 |
| **0.3 (baseline)** | 10 | 0 | 10/10 | 195.8 ± 2.1 | 0.075 ± 0.003 | 0.164 ± 0.050 | 0.133 ± 0.019 | 0.260 |
| 0.5 | 10 | 0 | 10/10 | 126.0 ± 2.6 | 0.071 ± 0.002 | 0.133 ± 0.054 | 0.136 ± 0.039 | 0.267 |

- **Mission time** scales slightly less than 1/v. A 2.5× speed-up gives a 2.2× shorter mission,
  because rotations in place, slow-down near goals and regulated slow-down near obstacles do not
  scale with the limit.
- **No accuracy cost was measured.** Tracking error, final pose error and clearance do not change
  beyond their scatter at up to 0.5 m/s.
- **Why:**
  - Regulated Pure Pursuit scales its lookahead with speed.
  - The collision monitor caps the speed at 0.15 m/s near obstacles ahead.
  - AMCL on the 360° scan updates often enough at this speed.
- **Limit:** speeds above 0.5 m/s were not tested.

## Test C: global planner

| Planner | Requests | Succeeded | Route length (m) | Distinct paths per leg | Round trip median (ms) | 90th pct (ms) | Min clearance to map obstacles (m) |
|---|---|---|---|---|---|---|---|
| NavFn (Dijkstra, baseline) | 60 | 60 | 53.13 | 1 | 21.7 | 36.7 | 0.54 |
| NavFn (A*) | 60 | 60 | 53.70 | 1 | 17.2 | 30.1 | 0.52 |
| Smac 2D | 60 | 60 | 53.47 | 1 | 14.2 | 26.1 | 0.49 |
| Theta* | 60 | 60 | 52.97 | 1 | 12.1 | 23.1 | 0.53 |

- **Method:**
  - Each planner plans the 6 route legs 10 times through `ComputePathToPose` on the static
    costmap (`scripts/planner_benchmark.py`).
  - Every planner returned exactly one distinct path per leg. Planning on a static map is
    deterministic, so repetition only measures timing.
- **Path length:** all four planners are within 1.4 % of each other. Theta* (any-angle) is the
  shortest; NavFn's A* mode is the longest.
- **Clearance:** all paths stay at least 0.49 m from the nearest mapped obstacle. That is just
  below the 0.55 m inflation radius: the planners cut through the outer, low-cost part of the
  inflation where the aisles are narrow.
- **Timing:** wall-clock round trips are all well under the 1 s replanning period (12–22 ms
  median). The timing was measured while simulation workers ran in parallel, so it is an upper
  bound.
- **Conclusion:** the planner is not a limiting factor on this map. NavFn was kept as the
  baseline.

## Test D: odometry noise

| Noise level | σ_d (m/√m) | σ_r (rad/√rad) | n | Re-run | Success | Mission time (s) | Tracking err (m) | Final pose err (m) | Recovery events |
|---|---|---|---|---|---|---|---|---|---|
| none (baseline) | 0 | 0 | 10 | 0 | 10/10 | 195.8 ± 2.1 | 0.075 ± 0.003 | 0.164 ± 0.050 | 0.0 |
| low | 0.01 | 0.02 | 10 | 1 | 10/10 | 195.5 ± 0.8 | 0.074 ± 0.006 | 0.145 ± 0.045 | 0.0 |
| high | 0.05 | 0.10 | 10 | 1 | 10/10 | 198.8 ± 2.3 | 0.156 ± 0.128 | 0.158 ± 0.075 | 0.2 ± 0.4 |

- **How the noise is applied.** `odom_noise` sits between the simulator and the stack. It adds
  Gaussian noise to every odometry increment, with variance proportional to the increment, so
  drift grows like σ√L, and republishes `/odom` and `odom → base_link`. The noisy odometry is
  therefore what AMCL, the controller and the local costmap all see.
- **AMCL absorbs the drift.** The final localization error stays at 0.15–0.16 m at every level.
  The 360° scan constrains the pose well enough that odometry only has to bridge about 0.1 m
  between filter updates.
- **High noise shows up downstream:**
  - The mission takes 3 s longer.
  - 2 of 10 trials needed a Nav2 recovery.
  - Tracking error doubles on average, with a large scatter.
- **The large scatter in tracking error comes from two route switches, not from lost
  localization.**
  - In `D_noise_high_t07` and the re-run `D_noise_high_t09`, on leg 3 (from (8, 4) to (−3, 6)),
    the robot left the first plan by up to 2.6 m: after a replan it took a different aisle.
  - On that leg the estimate stayed within 0.15 m of the truth.
  - Without these two trials the mean tracking error is 0.095 m, still above the baseline's
    0.075 m.
  - Leg 3 has two aisles of almost equal cost. Noisier odometry makes the replanned path flip
    between them more easily. This is consistent with the data, but not proven.
  - No such switch (tracking error above 0.2 m) occurred in any of the other 60 trials: baseline,
    low noise, speed and density.
- **Limits:**
  - The odometry drift itself was not logged separately, only the localization result.
  - The medium level was not run.

## Test E: obstacle density

| Boxes (0.6 m) | n | Success | Mission time (s) | True path (m) | Tracking err (m) | Final goal err (m) | Min clearance (m) | Collisions |
|---|---|---|---|---|---|---|---|---|
| 0 (baseline) | 10 | 10/10 | 195.8 ± 2.1 | 52.23 ± 0.10 | 0.075 ± 0.003 | 0.133 ± 0.019 | 0.260 | 0 |
| 2 on route | 10 | 10/10 | 197.8 ± 1.4 | 52.66 ± 0.05 | 0.114 ± 0.006 | 0.141 ± 0.029 | 0.271 | 0 |
| 4 (2 off route) | 10 | 10/10 | 197.4 ± 1.0 | 52.62 ± 0.10 | 0.113 ± 0.004 | 0.153 ± 0.034 | 0.273 | 0 |
| 4 on route | 10 | 10/10 | 199.3 ± 1.2 | 53.53 ± 0.31 | 0.083 ± 0.008 | 0.149 ± 0.028 | 0.215 | 0 |

- **Setup.** The boxes are spawned before the mission and are not in the saved map, so the robot
  discovers them with its lidars (`config/obstacles.yaml`).
- **A design error, kept on record.**
  - In the first 4-box set (`density_4`), boxes 3 and 4 lay 1.5 m and 2.1 m from the baseline's
    driven route, so they forced no detour. Its results match the 2-box set.
  - The set `density_4_route` places all four boxes on the driven route. Its 10 trials were run
    afterwards.
- **What changes with density.**
  - Every box is avoided: the robot centre passes 0.89–1.04 m from each box centre, against
    0.28–0.32 m without boxes.
  - Each detour costs little: four on-route boxes add 1.3 m of path (+2.5 %) and 3.5 s (+1.8 %).
    There are no recoveries and no collisions.
  - Minimum body clearance falls from 0.26 to 0.215 m with four boxes, because the detours
    squeeze the robot closer to the shelves.
- **Tracking error** is measured against the *first* plan of each goal. It therefore also counts
  replanning around boxes that are discovered after that plan was made. Its non-monotonic trend
  (0.114 for 2 boxes, 0.083 for 4 on route) reflects where the boxes sit relative to the sensor
  range, not how well the controller tracks.
- **Limit:** the boxes are static and isolated. Boxes that close an aisle are covered by the M4
  blocked-waypoint test, not here.

## Limits of the whole study

- **Simulation only.** The world is static apart from the spawned boxes. Lidar noise is
  Gazebo's default model.
- **The same route every time.** The conclusions hold for this warehouse and this 52 m route.
- **Harness throughput:**
  - Parallel trials share one CPU.
  - Mission times agree across serial and parallel runs (M4 run 1 vs the gate set).
  - The `/clock` stall (docs/05) was a cost of parallelism.
- **Ground truth** comes from the simulator's model pose; it is never fed back into the stack.

## Reproducing

```bash
python3 scripts/run_experiment.py --workers 3 --data-dir $PWD/data/raw/m5        # B, D, E (10 trials each)
scripts/run_planner_benchmark.sh                                                 # C
python3 scripts/run_m2_tuning.py --workers 2                                     # A (M2 tuning)
python3 scripts/analyze_m5.py                                                    # tables + plots
```
