# 02 — M1: Robot model, kinematics, and simulation

## Robot used

The robot is the stock Gazebo **Tugbot** from the Fuel world
`tugbot in warehouse` (world `world_demo`). No custom robot was built. The
parameters below are read from the model's DiffDrive plugin
(`movai/models/tugbot/1/model.sdf`, cached under `~/.gz/fuel`):

| Parameter | Value | Source |
|---|---|---|
| Wheel radius `r` | 0.195 m | DiffDrive `wheel_radius` |
| Wheel separation `b` | 0.5605 m | DiffDrive `wheel_separation` |
| Base mass | 46.2 kg | `base_link` inertial |
| Left / right drive joints | `wheel_left_joint`, `wheel_right_joint` (revolute) | DiffDrive `left_joint`, `right_joint` |
| Odometry frames | `odom` → `base_link` | DiffDrive `frame_id`, `child_frame_id` |
| Odometry rate | 20 Hz (plugin setting); ~18 Hz observed through the bridge | — |
| Front lidar | `scan_front`, bridged to `/scan/front` | `config/bridge.yaml` |

Differential-drive relation checked in the tests (for wheel angular speeds
`ω_R`, `ω_L`):

- `v = r/2 · (ω_R + ω_L)`
- `θ̇ = r/b · (ω_R − ω_L)`

## Simulation setup

- `worlds/tugbot_warehouse_m1.sdf` is a copy of the Fuel world with the robot
  start pose moved from the charging station (13.9, −10.6) to (3, −3).
  Everything else is unchanged.
- The simulator runs headless: `gz sim -s -r --headless-rendering <world>`.
- Each run starts a fresh simulator and bridge, so every run begins from the
  same pose. `scripts/run_m1_kinematics.sh` automates this.

## Test profiles

Commands go to `/cmd_vel`, and the bridge passes them to the DiffDrive plugin.

| Profile | Command | Expected |
|---|---|---|
| straight | `v = 0.3 m/s` for 4 s | path 1.2 m |
| rotate | `ω = 0.5 rad/s` for 4 s | yaw 2.0 rad |
| square | 4 × (1.0 m at 0.3 m/s, then π/2 at 0.5 rad/s) | path 4.0 m, yaw 2π |

Expected values are integrated from the commanded velocities, not from the
simulator's clock. Measured values come from `/odom` (path length and yaw
change) and from wheel velocities in `/joint_state`.

## Results

Full table: `results/reports/m1_kinematics_table.md`. Summary CSV:
`results/reports/m1_kinematics_summary.csv`. Raw time series: `data/raw/m1/`.

| Profile | Runs | Path error (%) | Yaw error (%) | Pass (≤10 %) |
|---|---|---|---|---|
| straight | 3 | 0.5 – 6.5 | — | yes |
| rotate | 3 | — | 1.3 – 1.8 | yes |
| square | 3 | 0.7 – 0.9 | 2.6 – 2.8 | yes |

Square closure (distance between start and end) was 0.06 – 0.10 m, about 2 %
of the 4 m path. Closure is not part of the brief's pass criterion but is
recorded.

Plots:

- `results/plots/m1_square_paths.png`: odometry paths of the three square runs.
- `results/plots/m1_commanded_vs_measured.png`: commanded and wheel-derived speeds for straight and rotate runs.

Regenerate the table and plots with `python3 scripts/analyze_m1.py`.

## Findings

1. **Wheel tracking is ideal in this simulation.** The wheel-derived speed
   equals the commanded speed to within the sampling resolution. For example,
   `v = 0.3 m/s` gives `ω_wheel = 1.5385 rad/s = 0.3 / 0.195`, the exact
   value. The DiffDrive plugin sets wheel joint velocities directly from
   `/cmd_vel`, with no lag and no torque limit. Consequently the steady-state
   wheel-speed error is 0 %. This matters for M2 (see below).
2. **Start-up transient.** Speed builds up over about 0.3 s after each command
   change. Start-up is part of the measured run. The steady-state error is
   reported separately from the total path error.
3. **Charging station collision.** Starting at the Fuel world's default pose
   (13.9, −10.6), a forward command stops after about 0.5 m, when the robot
   hits the charging station at x ≈ 14.4. This is why the test pose was moved.
4. **Blocked aisle near x = 0.** From (0, −4), (0, −6) and (0, −8), a +x command
   produced almost no motion. The cause was not identified. (3, −3) is
   unobstructed, so it is the start pose used.
5. **Teleporting the robot breaks its drive.** Moving the Tugbot with
   `/world/world_demo/set_pose` in a running simulation left the wheels
   unresponsive. The tests therefore restart the simulator for each run
   instead of teleporting.
6. **Stale bridge processes corrupt odometry.** `parameter_bridge` nodes from
   earlier launches outlive the launch file. While they ran, `/odom` jumped
   between sources, with path lengths in the hundreds of metres. The runner now
   kills bridge nodes by node name. Results before that fix were discarded.

## Gate evaluation

| Criterion (brief §III-B) | Result | Evidence |
|---|---|---|
| Command interface | Pass. Forward and angular commands produce the expected motion; the rotate test turns +z (CCW). | `results/reports/m1_kinematics_table.md` |
| Odometry and transforms | Pass with a caveat. `/odom` and `/tf` publish continuously (~18 Hz). The square closure is small, with no unexplained jumps. The only transform is `odom → base_link`. | `docs/evidence/m0/topic_rates.txt` |
| Sensor stream | **Not verified.** `/scan/front` publishes at ~8 Hz, but obstacle ranges have not been checked for plausibility. | — |
| Kinematic check | Pass. All straight and rotate runs are within 10 % on path and yaw. | `results/reports/m1_kinematics_table.md` |
| Repeatability | Pass. Three square runs completed with no simulator or controller failure. Deviations are recorded above. | `data/raw/m1/square_run{1,2,3}.csv` |

The sensor-stream criterion is still open. It needs a check that the front
lidar sees a placed obstacle at the expected range.

## Consequence for M2

Because the plant is ideal, a P/PI/PID comparison of wheel-speed tracking on
this robot will show no difference between controllers. Either the test needs a
plant with real wheel dynamics (for example, a torque-driven wheel joint
instead of the DiffDrive plugin), or the M2 comparison has to be framed around
that limitation. See the open question in the M2 notes.
