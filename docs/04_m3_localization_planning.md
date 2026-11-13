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
