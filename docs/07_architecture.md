# 07 — System architecture and technical defense

This document traces one navigation goal from the mission manager to wheel motion, and back
through the sensors. For every component it names the inputs, outputs, key parameters and
failure modes. All parameters quoted are in `ros2_ws/src/courier_bringup/config/`.

## Data flow

```
                     config/waypoints.yaml
                              │
                    ┌─────────▼──────────┐   NavigateToPose (action)
                    │  mission_manager   │──────────────────────────────┐
                    │  (M4, ours)        │◀── feedback: recoveries,     │
                    └─────────┬──────────┘    result: SUCCEEDED/ABORTED │
          zero /cmd_vel on    │ safe stop                               ▼
          ┌───────────────────┘                          ┌──────────────────────────┐
          │                                              │ bt_navigator             │
          │                     ComputePathToPose  ┌─────│ BT: replan at 1 Hz,      │
          │                    ┌───────────────────┘     │ recoveries on failure    │
          │                    ▼                         └───────┬──────────────────┘
          │        ┌───────────────────────┐   /plan             │ FollowPath (action)
          │        │ planner_server (NavFn)│─────────────────────▼
          │        │ global costmap (map): │           ┌───────────────────────────┐
          │        │ static + scan + infl. │           │ controller_server (RPP)   │
          │        └───────────▲───────────┘           │ local costmap (odom):     │
          │                    │                       │ static + front/back scan  │
          │                    │                       └─────────────┬─────────────┘
          │                    │                cmd_vel_smoothed     │  (behavior_server
          │                    │                                     ▼   publishes here too)
          │                    │                       ┌───────────────────────────┐
          │                    │                       │ collision_monitor         │
          │                    │                       │ slow zone 0.15 m/s ahead  │
          │                    │                       └─────────────┬─────────────┘
          └───────────────────────────────────────────────▶ /cmd_vel │
                               │                                     ▼
                               │                       ┌───────────────────────────┐
                               │                       │ ros_gz_bridge → Gazebo    │
                               │                       │ DiffDrive: (v, ω) → wheel │
                               │                       │ speeds → physics          │
                               │                       └─────────────┬─────────────┘
                               │        /odom, /tf (odom→base_link), │ /scan/front, /scan/back,
                               │        /joint_state                 │ /scan/omni/points
                               │                                     ▼
                    ┌──────────┴──────────┐   /scan/omni_2d  ┌───────────────────┐
                    │ AMCL: map→odom      │◀─────────────────│ cloud_to_scan     │
                    │ (likelihood field)  │                  │ (ours)            │
                    └─────────────────────┘                  └───────────────────┘
```

The control layers are deliberately separate, as the challenge requires:

| Layer | Component | Regulates | Rate |
|---|---|---|---|
| Mission | `mission_manager` | Which goal is next, retries, safe stop | event-driven, 10 Hz tick |
| Route | `planner_server` (NavFn) | Collision-free path through the global costmap | on request, plus BT replanning at 1 Hz |
| Path tracking | `controller_server` (Regulated Pure Pursuit) | (v, ω) to follow the path | 20 Hz |
| Safety | `collision_monitor` | Caps speed when something is close ahead | per command |
| Actuator | Gazebo DiffDrive (wheel speed) / `wheel_pid` (M2) | Wheel angular velocity | physics rate |
| State estimation | DiffDrive odometry, AMCL | `odom → base_link`, `map → odom` | 50 Hz; per update |

## One goal, step by step

1. **Mission manager → bt_navigator.**
   - `mission_manager` sends `NavigateToPose` with the next waypoint in the `map` frame.
   - *Failure modes:*
     - The action server is not up. The manager waits for `server_is_ready()` before starting.
     - The goal is rejected, which counts as a failed attempt.
     - No result arrives before `goal_timeout_s` (120 s). The goal is cancelled and recorded as
       `TIMEOUT`.
2. **bt_navigator** runs `navigate_to_pose_w_replanning_and_recovery.xml`.
   - It calls `ComputePathToPose` at 1 Hz, so the plan follows new obstacles.
   - It passes each plan to `FollowPath`.
   - If planning or following fails, it runs recoveries: clearing the costmaps, spin, wait and
     back-up. They are counted in the feedback's `number_of_recoveries`.
   - *Failure mode:* recoveries exhausted, which gives an `ABORTED` result.
3. **planner_server (NavFn, Dijkstra).**
   - *Inputs:* the global costmap, built from the static map, an obstacle layer on the front scan,
     and inflation of 0.55 m.
   - *Output:* `/plan`.
   - *Parameters:*
     - `tolerance` 0.5: if the goal cell is not free, the path ends at the nearest free cell within
       0.5 m.
     - `allow_unknown` true.
   - *Failure modes:*
     - **The goal is in an obstacle or outside the map.** The planner aborts. This is M4 failure
       test 1, the unreachable goal.
     - **The path ends short of the goal.** See M3: the goal checker is then satisfied up to 0.75 m
       from the requested goal.
4. **controller_server (Regulated Pure Pursuit).**
   - *Inputs:* the path, the robot pose in `odom`, and the local costmap.
   - *Output:* `cmd_vel_smoothed`.
   - *Parameters:*
     - `desired_linear_vel` 0.3 m/s; this is M5 test B.
     - Lookahead 0.3–0.9 m.
     - Rotate-to-heading above 45°.
     - Regulated slow-down near obstacles and on tight curves.
   - *Goal checker:* `xy_goal_tolerance` 0.25 m.
   - *Progress checker:* the robot must move 0.5 m within 15 s.
   - *Failure modes:*
     - No progress (blocked), which leads to `ABORTED` and then BT recoveries.
     - A collision is predicted ahead of the carrot.
5. **collision_monitor.**
   - Limits speed to 0.15 m/s while front-scan points are inside a 0.65 m × 0.8 m zone ahead.
   - Publishes the final `/cmd_vel`.
   - *Failure mode:* the zone covers only the front, so reversing is not protected. This is why
     the BackUp recovery relies on the local costmap; see M4.
6. **Bridge → Gazebo DiffDrive.**
   - Converts (v, ω) to wheel speeds: ω_R,L = (v ± ω b/2)/r, with r = 0.195 m and b = 0.5605 m.
   - The plugin drives the wheel joints, and the physics engine moves the robot.
   - **Wheel-speed regulation.** In M2 the plugin's actuation tracked the commanded wheel speed.
     Our `wheel_pid` node closes an explicit P/PI/PID loop around the measured `/joint_state`
     velocities, and that is what M2 and M5 test A characterise. The node is not inserted in the
     Nav2 path: the plugin already regulates wheel speed, and a second loop in series would only
     add lag. Test A shows the trade-off a real robot would face (docs/03).
7. **Sensors back to the stack.**
   - *Wheel odometry.* `/odom` and `odom → base_link` are integrated from the wheels. They are
     smooth, but they drift: up to 3.4 m against ground truth over the 52 m route.
   - *Planar lidars.* `/scan/front` (0.14 m high, ±84°, 5 m) marks both costmaps. `/scan/back`
     marks the local costmap only; it was added there after the M4 run-1 collision during a
     BackUp recovery (docs/05).
   - *Omni lidar.* `/scan/omni/points` is flattened by `cloud_to_scan` into `/scan/omni_2d`
     (360°, 20 m), which AMCL matches against the map.
   - *AMCL output.* AMCL publishes `map → odom`, so `map → base_link` stays within 0.22 m of the
     truth while the odometry drifts.
8. **How feedback changes the next action.**
   - **Costmap → planner.** A box dropped onto the route is marked in both costmaps within one
     update (M3 obstacle check). At the next 1 Hz replan, the path bends around it. The plan's
     closest approach to the box centre goes from 0.015 m (straight through it) to 0.78 m.
   - **Costmap → controller.** RPP slows down near the inflated cells. The collision monitor caps
     the speed if the box is close ahead.
   - **Localization → goal checking.** A localization correction moves `map → odom`. The planner
     (in `map`) and the goal check both use the corrected pose, so the robot keeps driving until it
     is within tolerance *according to the estimate*. Localization error therefore becomes
     goal-reaching error. In the first M3 baseline, a 0.90 m localization error (peak 7 m) left the
     robot 4.58 m from goal (−2, −1) (docs/04).
   - **Mission manager.** It sees only the action result and the feedback. On failure it clears
     the costmaps, retries once, and then skips to the next waypoint.
   - **Ground truth.** `/ground_truth/pose` is never fed back into the stack. It is used only to
     score trials.

## Frames

See docs/04, "Frames and transforms":

```
map ─(AMCL)→ odom ─(DiffDrive)→ base_link ─(static)→ front lidar, omni lidar
```

The planner and the BT work in `map`. The controller, the local costmap and the behaviors work
in `odom`, which is continuous.

## Where each claim is measured

| Claim | Evidence |
|---|---|
| Odometry follows the commanded motion within 10 % | docs/02, `results/reports/m1_kinematics_table.md` |
| P/PI/PID trade-offs | docs/03, `results/reports/m2_tuning_table.md`, `results/plots/m2_tuning.png`, M5 test A |
| Localization error 0.045 m mean / 0.22 m max over the route | docs/04, `results/reports/m3_localization_table.md` |
| An obstacle reaches the scan → costmap → plan | docs/04, `data/raw/m3/obstacle_check.csv` |
| Mission reliability and failure handling | docs/05, `results/reports/m4_gate_mission_summary.md`, `m4_run1_…`, `m4_run2_…` |
| Effects of speed, planner, odometry noise and obstacle density | docs/06, `results/reports/m5_tables.md` |
