# 04 — M3: Mapping, localization, and planning

Status: **passed** (gate decision at the end of this document). The first attempt (below, kept as
recorded) did not pass. The diagnosis and the two controlled changes that followed are documented
in order.

## First attempt (as recorded at the time)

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

The seed-2 map was saved as `maps/courier_map.{pgm,yaml}` (now `maps/courier_map_front_scan.*`). It is sparse. The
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

**Measurement bug found and fixed.** The first version of this test received the model pose only
about every 0.75 s, against the 20 Hz publish rate. Each Gazebo update is a burst of about 15 link
poses on the same topic, and the default bridge and subscriber queues dropped most model entries.
The stale truth showed up as spurious error while driving: an apparent 0.43 m jump "before the
robot moved", and a mean error inflated by about 0.15 m. Deep queues on the bridge
(`subscriber_queue`/`publisher_queue` 200) and in `GroundTruth` restore 20 Hz (199 distinct
updates in 9.9 s). All tables below were re-measured after the fix. Values taken at the end of a
goal, after a 1 s stop, did not change materially.

**Baseline re-test (front-scan map `maps/courier_map_front_scan.yaml`, AMCL on the front scan):**

| Goal | Plan ends from goal | Nav2 result | True distance to goal | Localization error at end |
|---|---|---|---|---|
| (2, 0) | 0.22 m | SUCCEEDED | 0.46 m | 0.03 m |
| (0, 3) | 0.00 m | ABORTED | 0.82 m | 0.40 m |
| (−2, −1) | 0.25 m | ABORTED | 4.58 m | 0.90 m (peak 7.08 m during the attempt) |

Stationary test: 569 samples over 60 s, error 0.000 m. This is expected, and it is not evidence that
localization works. AMCL does not update until the robot moves (`update_min_d` 0.1 m), and
odometry does not drift at rest. The meaningful stationary checks are the end-of-goal measurements,
taken after the robot has stopped (see the per-goal tables).

**Cause of `SUCCEEDED` far from the goal (open problem 2).** Goal (2, 0) is, in the front-scan
map, an unknown cell 0.22 m from an occupied cell. That is inside the robot's inscribed radius.
NavFn (`tolerance: 0.5`) therefore returns a path to the nearest feasible cell, 0.22 m short. The
controller's goal checker (`xy_goal_tolerance` 0.25) tests the robot against the *end of the
path*, not the requested goal, so the two allowances add up (0.22 + 0.25 ≥ 0.46 m). Localization
was accurate here (0.03 m), so this is a planning and goal-checking effect. Remedies: choose goals
in known free space, and have the mission manager check the reached position independently. The
mission manager does this, with ground truth for evaluation.

**Cause of the localization error (open problem 1).** The estimate tracks the truth within 0.03 m
on the first leg, which runs through mapped space. It diverges on the leg towards (0, 3): 1.1 m at
t = 97 s, then 5–7 m with a yaw error of 2–3 rad. Over the same period, odometry alone is off by
only 0.36–0.59 m. **AMCL is making the estimate worse than dead reckoning.** It matches the
5 m, ±84° front scan against a map that is 67 % unknown and finds false matches. Goals (0, 3) and
(−2, −1) lie in cells that are 100 % unknown within 0.6 m.

**Hypothesis.** The cause is the sparse map together with the narrow, short sensor, not the AMCL
noise parameters. Tuning AMCL first would not address it. The next controlled change is the
sensor used for mapping and localization.

## Change 1: map from a 360° scan

The Tugbot also carries a 16-layer omni lidar (±15° vertical, 100 m range, 0.53 m above the floor).
`courier_bringup/cloud_to_scan.py` flattens its point cloud into a planar 360° scan,
`/scan/omni_2d`:
- It keeps returns 0.18–0.83 m above the floor.
- It takes the nearest return in each 0.5° bin.
- It drops returns that land on the robot body.
- It caps the range at 20 m.

Check against the front lidar on shared bearings: 1.75 / 1.75 m, 3.68 / 3.68 m, 2.15 / 2.16 m,
3.56 / 3.59 m. The omni slice also returned 11.7 m straight ahead, where the front lidar returned
nothing (beyond 5 m).

`launch/sensors.launch.py` now groups the bridge, both lidar static transforms and
`cloud_to_scan`; the mapping and nav launches include it. SLAM Toolbox uses `/scan/omni_2d` with
`max_laser_range` 20 m; everything else is unchanged.

Mapping run: `scripts/run_m3_mapping.sh omni_seed1 600 1`. It uses the same reactive explorer, now
with seed 1, for 600 s of simulated time from a fresh simulator.

| Map | Scan | Free area | Occupied area | Known cells | SLAM pose error at end |
|---|---|---|---|---|---|
| `courier_map_front_scan` (old) | front, 5 m, ±84° | 227 m² | 9.6 m² | 32.8 % | not measured |
| `courier_map` (new) | omni slice, 20 m, 360° | 704 m² | 27.9 m² | 53.7 % | 0.0075 m after 600 s |

The known-cell percentage depends on the map's bounding box, so free area is the better coverage
measure: it is 3.1× larger. The new map shows the warehouse walls, both shelf rows and the large
shelves to the south (`results/plots/m3_maps.png`). The SLAM pose agrees with ground truth to
7.5 mm at the end of the run, so the map is geometrically consistent with the world. Data:
`results/reports/m3_map_coverage.csv`.

Side effect: camera images and the unused point clouds are now `lazy` in the bridge (bridged
only while something subscribes). Bridge CPU use fell from 73 % to 13 % of a core (`top`, nav
stack running), which speeds up the simulation.

## Change 2: AMCL on the 360° scan

Two runs on the new map, each from a fresh simulator, with the same six goals (the M4 route,
`config/waypoints.yaml`). The only difference between them is AMCL's scan
(`config/m3_variants/amcl_front_scan.yaml` vs `amcl_omni_scan.yaml`). `max_beams` was scaled with
the field of view (60 over 168° vs 180 over 360°) to keep a similar beam density.

| Configuration | Samples | Mean loc. error | 95th pct | Max | Max odometry error | Goals succeeded | Max true goal distance |
|---|---|---|---|---|---|---|---|
| old map, AMCL front scan (baseline, 3 goals) | 827 | 2.280 m | 6.868 m | 7.084 m | 0.719 m | 1/3 | 0.463 m |
| new map, AMCL front scan | 2388 | 0.108 m | 0.210 m | 0.399 m | 3.386 m | 6/6 | 0.311 m |
| new map, AMCL omni scan | 2207 | 0.045 m | 0.106 m | 0.224 m | 3.038 m | 6/6 | 0.248 m |

The baseline row uses a different map and different goals. It shows the starting point and is not
a controlled comparison; the last two rows are.

- **The map was the dominant cause.** With the new map, even the front-scan AMCL reaches all six
  goals, and its error falls by a factor of about 20.
- **The 360° scan halves the remaining error** (mean 0.108 → 0.045 m, max 0.40 → 0.22 m). The
  extra beams to the sides and rear constrain the pose along the aisles, where the front scan
  sees few features.
- **Odometry alone is not good enough** for the 55 m route. The DiffDrive odometry drifts up to
  3.0–3.4 m from the truth, while AMCL keeps the estimate within 0.22 m. This also answers the
  M1 question: odometry matches the commanded motion, but over long routes it drifts from the
  true motion.
- With this configuration, every goal ended 0.12–0.25 m from the goal: the 0.25 m goal tolerance
  plus a few centimetres of localization error.

`config/nav2_params.yaml` now uses the omni scan for AMCL. Per-goal tables and the error plot:
`results/reports/m3_localization_table.md` and `results/plots/m3_localization_error.png`, which
are regenerated by `scripts/analyze_m3.py`.

## Planning

- **Baseline goals.** `ComputePathToPose` returned a path (`error_code` 0) for all three
  original goals. On the old map, two of them lay in unknown space, which is planned through
  only because `allow_unknown: true`.
- **New map.** The planner returned a valid path to all six route goals, each ending exactly at
  its goal (plan end 0.00 m from the goal, `data/raw/m3/newmap_*_goals_results.csv`). Nav2 then
  drove to each one with `SUCCEEDED`, finishing 0.12–0.25 m from the goal by ground truth.

## Obstacle representation (`scripts/obstacle_check.py`)

The test, on a fresh simulator with the robot at the start pose:
1. Plan to (4, 0).
2. Spawn a static 0.5 × 0.5 × 0.6 m box at map (1.6, 0) through the Gazebo `create` service
   (`scripts/spawn_obstacles.py`).
3. Wait 8 s, read both scans and both costmaps, and plan again.

The costmap check applies the `costmap_updates` patches to the latched full grid. The first
version of the script read only the full grid, which predates the box, so it reported 0.

| Quantity | Measured | Expected | Pass |
|---|---|---|---|
| front lidar range at 0° before the box | inf (nothing within 5 m) | longer than the box distance | yes |
| front lidar range at 0° after | 1.129 m | 1.35 − 0.221 = 1.129 m | yes |
| omni scan range at 0° after | 1.535 m | 1.35 + 0.1855 = 1.536 m | yes |
| local costmap at the box face | 100 (lethal) | 100 | yes |
| global costmap at the box face | 100 (lethal) | 100 | yes |
| plan's closest approach to the box centre, before | 0.015 m (straight through) | < 0.25 m | yes |
| plan's closest approach to the box centre, after | 0.78 m | ≥ 0.65 m (half box + 0.4 m robot radius) | yes |

Data: `data/raw/m3/obstacle_check.csv`. Nav2 then drove around the box to (4, 0); see the RViz
capture below.

## RViz visualization (`ros2 launch courier_bringup nav.launch.py rviz:=true`)

`config/nav.rviz` shows the following, with the fixed frame `map`:
- the map;
- the global costmap and the local costmap;
- the front scan and the omni scan;
- the AMCL particle cloud;
- the global plan (`/plan`) and the local plan;
- the robot footprint;
- the TF frames `map`, `odom`, `base_link` and both lidar frames.

The Navigation 2 panel shows the lifecycle state and the goal feedback.

`results/plots/m3_rviz.png` was captured during the obstacle test. It shows the map, both
costmaps with the inflated box, and the green global plan curving around the box while Nav2 drives
to (4, 0). Navigation and localization are reported active, with 0 recoveries.

`docs/evidence/m3/display_topics.txt` records the topic rates at the same time:
- The scans stream continuously.
- `/map`, the costmaps and `/plan` are latched or event-driven, so a rate check sees no new
  messages while the robot is idle.
- The `/scan/omni_2d` rate recorded there (65 Hz) exposed a cleanup bug. `scripts/stop_sim.sh`
  did not stop `cloud_to_scan`, so ten instances from earlier launches were each republishing the
  same scan. The copies were identical (same data and timestamp), and SLAM and AMCL skip scans
  that arrive within their minimum interval or motion threshold, so earlier results are not
  affected. The script now stops `cloud_to_scan` and RViz as well.

## Frames and transforms

TF tree captured by `tf2_tools view_frames` with the nav stack running
(`docs/evidence/m3/tf_tree.pdf`):

```mermaid
flowchart LR
    map(["map"]) -->|AMCL| odom(["odom"])
    odom -->|Gazebo DiffDrive| base(["base_link"])
    base -->|static| front(["tugbot/scan_front/scan_front"])
    base -->|static| omni(["tugbot/scan_omni/scan_omni"])
```

| Transform | Published by | Rate and meaning |
|---|---|---|
| `map → odom` | AMCL (during mapping: SLAM Toolbox) | Updated after each filter update (every 0.1 m or 0.1 rad of motion). It is the correction that makes odometry agree with the map. It moves in jumps, which keeps `odom → base_link` smooth. |
| `odom → base_link` | Gazebo DiffDrive, through the bridge (`/tf`) | Continuous and smooth. It is integrated from the wheels and drifts without bound: up to 3.4 m on the 55 m route. |
| `base_link → tugbot/scan_front/scan_front` | `static_transform_publisher` (`sensors.launch.py`) | Fixed: (0.221, 0, 0.1404) m. It places front-scan points in the robot frame. |
| `base_link → tugbot/scan_omni/scan_omni` | `static_transform_publisher` | Fixed: (−0.1855, 0, 0.5318) m. |

**Direction.** Each transform gives the pose of the child frame in the parent frame. For example,
`map → base_link`, the composition of the first two, is the robot's pose in the map. Nav2 uses it
for the global costmap and the BT navigator. The local costmap and the controller work in `odom`,
which is smooth: a localization jump does not make the controller jerk. Scan points are
transformed sensor → `base_link` → `odom`/`map` before they are marked in a costmap.

**Frame roles.**
- `map`: the fixed world frame of the saved map. Goals are given in it.
- `odom`: continuous, but drifts.
- `base_link`: the robot body, centred between the wheels.
- Sensor frames: where each scan is measured.

The ground-truth pose (`/ground_truth/pose`) is deliberately *not* on `/tf`. It is used for
evaluation only.

## Acceptance criteria

| Criterion | Evidence | Result |
|---|---|---|
| Map generation: saved and reloaded in a fresh launch | `maps/courier_map.yaml`, saved by `run_m3_mapping.sh`. Every localization run and the obstacle test loaded it in a fresh launch (`nav.launch.py`, map server active). | pass |
| Localization: stable while stationary, tracks during controlled motion | Stationary 60 s: 0.000 m. At each of 6 stops after motion: 0.04–0.14 m (0.14 m at the last goal). While driving the 55 m route: mean 0.045 m, max 0.224 m (`m3_localization_table.md`). | pass |
| Planning: valid path to ≥ 3 reachable goals | 6/6 route goals, each plan ending at the goal; 3/3 original goals | pass |
| Visualization: map, pose, scan, path and costmap in RViz | `config/nav.rviz`, `results/plots/m3_rviz.png`, `docs/evidence/m3/display_topics.txt` | pass |
| Obstacle representation: placed obstacle in sensor data and costmap | `obstacle_check.csv`: 8/8 checks | pass |
| Frame explanation | the section above and `docs/evidence/m3/tf_tree.pdf` | pass |

**Gate decision: M3 passed.** The saved map is reused, localization tracks the robot to within
0.22 m over the whole route, and the planner produces valid paths to every test goal.

**Remaining limitations, carried into M4:**
- The goal checker tests against the end of the path. A goal inside inflated cost can therefore
  report `SUCCEEDED` up to `tolerance` + `xy_goal_tolerance` = 0.75 m away. The mission manager
  records the true distance for every goal.
- The costmap obstacle layers use only the front lidar. Obstacles to the side or behind are not
  marked until the robot turns towards them.
