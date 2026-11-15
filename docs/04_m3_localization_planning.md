# 04 — M3: Mapping, localization, and planning (partial)

Status: **not passed.** Mapping and planning work. Localization does not yet meet
its criterion, and the RViz visualization and frame-explanation items are not done.

## Frames

| Frame | Source |
|---|---|
| `map` | AMCL on the saved map (`maps/courier_map.yaml`); during mapping, SLAM Toolbox |
| `odom` | Gazebo DiffDrive plugin (via `/tf`, `odom → base_link`) |
| `base_link` | robot body |
| `tugbot/scan_front/scan_front` | static transform from `base_link` at (0.221, 0, 0.1404) m, from the Tugbot SDF `scan_front_joint` |

The saved map's origin is the SLAM start pose, which corresponds to the robot's
start in `worlds/tugbot_warehouse_m1.sdf`, world (3, −3). AMCL starts at map (0, 0, 0).

## Mapping (SLAM Toolbox, `launch/mapping.launch.py`)

Reactive exploration with `scripts/explore_mapping.py` (fixed seed, simulated time):

| Run | Exploration | Known cells |
|---|---|---|
| seed 1, 240 s | 10 turns | 23.7 % |
| seed 2, 600 s | stopped by the wall-clock timeout before 600 s of sim time | 32.8 % |

The seed-2 map is saved as `maps/courier_map.{pgm,yaml}`. It is sparse. The
front lidar is planar, with 5 m range, and the exploration is short. Coverage
is too low for a reliable mission-scale map.

## Planning (Nav2 `planner_server`, NavFn)

`ComputePathToPose` succeeded with `error_code: 0` for goals (2, 0), (0, 3) and (−2, −1) in map coordinates.

## Localization and navigation (`launch/nav.launch.py`, `config/nav2_params.yaml`)

All Nav2 nodes reach the active state. Navigation nodes are launched directly, not
through `navigation_launch.py`, which starts a docking server that aborts bringup on this robot.

Measured with Gazebo ground truth (world pose minus start (3, −3)):

| Test | Goal | AMCL estimate | Ground truth | Result |
|---|---|---|---|---|
| 1 | (2, 0) | (1.57, 0.12) | (1.54, 0.12) | Estimate agrees with truth. Nav2 reported `SUCCEEDED`, but the robot stopped 0.46 m short of the goal (tolerance 0.25 m). |
| 2 | (0, 3) | (0.23, 3.01) | (0.13, 3.80) | Estimate is 0.79 m off in y. Nav2 reported `SUCCEEDED`. |

The second test fails the localization criterion. In the first test, the
result was `SUCCEEDED` at a distance well outside tolerance. The goal-checker
result therefore cannot be trusted as-is.

## Open problems

1. **Localization error grows during motion.** The cause is not yet identified.
   Candidates: the odometry drifts relative to the robot, the saved map is
   inaccurate in the aisle where the robot travelled, or AMCL is configured
   poorly (the particle count and motion-model noise were not tuned).
2. **`SUCCEEDED` at 0.46 m from the goal.** Needs checking against the goal
   checker and the pose used for it.
3. **Sparse map.** Needs a longer or better-covered exploration, or a second lidar.
4. **Not done:** the RViz visualization item, the obstacle-in-scan-and-costmap check, and
   the stationary localization test.

These issues have to be fixed before M4 (mission manager) can give meaningful results.

## Diagnosis with ground-truth instrumentation (re-test of the baseline)

**Instrumentation added.**
- The robot's true world pose is bridged from Gazebo (`/model/tugbot/pose`, model entry with
  frame `world_demo`) to `/ground_truth/pose`. It goes on its own topic, never `/tf`, so it cannot
  reach the navigation stack.
- `scripts/localization_test.py` compares the true pose with the estimate Nav2 actually uses, the
  `map → base_link` transform (AMCL's `map → odom` composed with odometry), at 10 Hz.
- For each goal, the script first asks the planner for a path and records where that path ends
  relative to the goal.
- `scripts/run_m3_localization.sh <label>` runs a 60 s stationary test and the three-goal test
  from a fresh simulator.
- Raw data: `data/raw/m3/baseline_*`. Summary: `results/reports/m3_localization_summary.csv`.

**Baseline re-test (unchanged map and parameters):**

| Goal | Plan ends from goal | Nav2 result | True distance to goal | Localization error at end |
|---|---|---|---|---|
| (2, 0) | 0.22 m | SUCCEEDED | 0.50 m | 0.04 m |
| (0, 3) | 0.00 m | SUCCEEDED | 0.65 m | 0.87 m |
| (−2, −1) | 0.00 m | ABORTED | 4.90 m | 3.79 m |

Stationary test: 568 samples over 60 s, error 0.000 m. This is expected, and it is not evidence that
localization works. AMCL does not update until the robot moves (`update_min_d` 0.1 m), and
odometry does not drift at rest.

**Cause of `SUCCEEDED` far from the goal (open problem 2).** There are two separate effects.
1. **Goal (2, 0).** In the saved map, this goal is an unknown cell 0.22 m from an occupied cell,
   which is inside the robot's inscribed radius. NavFn (`tolerance: 0.5`) therefore returns a path
   to the nearest feasible cell instead, which here is 0.22 m short. The controller's goal checker
   (`xy_goal_tolerance` 0.25) tests the robot against the *end of the path*, not the requested
   goal. The two allowances add up: 0.22 + 0.25 ≥ 0.46 m. Localization was accurate (0.04 m),
   so this is a planning/goal-checking effect, not a localization one.
2. **Goal (0, 3).** The plan reached the goal. The robot stopped where *it believed* it was within
   tolerance, but the estimate was 0.87 m off. This one is a localization error.

**Cause of the localization error (open problem 1).** The error trace shows the estimate jumping
0.43 m during the first AMCL update, before the robot has moved, and then diverging once the
robot leaves the small mapped area. The yaw error reaches 0.8–2.5 rad. Goals (0, 3) and
(−2, −1) lie in cells that are 100 % unknown within 0.6 m. AMCL's likelihood field has almost
nothing to match there: the only scan is the 5 m, ±84° front lidar against a map that is 67 %
unknown. Particles therefore drift with whatever partial match they find. The error does not grow
with time while the robot is stationary. It grows with distance travelled into unmapped space.
Odometry drift is not ruled out by this test. M1 compared odometry with *commanded* motion
(0.5–6.5 % path error, at most 2.8 % yaw error), not with ground truth. The next test therefore
logs `odom → base_link` against the true pose as well.

**Working hypothesis.** The main cause is the sparse map together with the narrow, short sensor.
Tuning AMCL first would not address that. The next controlled change is therefore to the sensor
used for mapping and localization (see the next section).
