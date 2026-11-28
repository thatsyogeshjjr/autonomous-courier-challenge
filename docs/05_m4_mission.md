# 05 — M4: waypoint mission, obstacle response and failure handling

## What was built

- **`mission_manager`** (`courier_bringup/mission_manager.py`, logic in `mission_logic.py`, unit
  tests in `test/test_mission_logic.py`):
  - A `NavigateToPose` action client that drives a list of waypoints (`config/waypoints.yaml`:
    6 goals, ≈ 52 m round trip through the warehouse).
  - State machine: `IDLE → SENDING → ACTIVE → (next goal | RETRYING) → … → DONE`, or
    `SAFE_STOP`.
  - **Failure handling:**
    - A goal that is aborted, rejected or times out (`goal_timeout_s` 120 s) gets one retry,
      after both costmaps are cleared.
    - A second failure skips the goal and continues with the next waypoint.
    - Two consecutive skipped goals trigger `SAFE_STOP`: cancel, publish zero `/cmd_vel`, end the
      trial.
  - **Start condition:** the mission waits until four things are available: sim time, ground
    truth, `map → base_link`, and the action server.
  - A wall-clock watchdog reports which start condition is missing (see "Harness failures").
- **Per-trial logging** (`log_dir`):
  - One row per trial in `trials.csv`, appended under `flock` so parallel workers can share
    the file.
  - `<id>_events.csv`: every state transition and action event.
  - `<id>_trace.csv`: true pose, estimated pose and body clearance at 5 Hz.
  - `<id>_plans.csv`: the global plan of every goal attempt.
- **Logged metrics:**
  - Outcome and termination reason.
  - Mission time (simulated).
  - Goals reached.
  - Planned and true path length.
  - Minimum body clearance and the collision flag.
  - Nav2 recoveries, mission retries and recovery events.
  - Final goal error and final localization error, both against ground truth.
- **Success criterion.** This was fixed before testing. A trial succeeds only if all of these
  hold:
  - Every goal reports `SUCCEEDED`.
  - At each success the true position is within 0.5 m of the goal.
  - There is no collision: the body clearance, measured by the front and back lidars against the
    footprint, never drops below 0.02 m.
  - The mission ends within 900 s.
- **Trial runner** (`scripts/run_experiment.py` + `scripts/run_one_trial.sh`):
  - Every trial gets a fresh simulator in its own `GZ_PARTITION` and `ROS_DOMAIN_ID`, so several
    trials run in parallel without crosstalk.
  - Obstacles can be placed before the mission or dropped during it
    (`scripts/spawn_obstacles.py`, `config/obstacles.yaml`).
  - The trial set is `config/m4_trials.yaml`.

## Trial set

| Config | Trials | What it tests |
|---|---|---|
| `baseline` | 10 | The frozen configuration: reliability (gate ≥ 8/10) |
| `obstacle_late` | 3 | Obstacle response: a 0.6 m box (`route_block`) is dropped onto leg 2, at (7, 1), *after* the mission has started (the trigger is the log line of goal 1) |
| `unreachable_goal` | 2 | Failure case 1: goal 3 replaced by (−25, 6), outside the map (`waypoints_unreachable.yaml`) |
| `blocked_wp4` | 2 | Failure case 2: waypoint 4 (−12, 6) walled in on all four sides (`ring_wp4`) |

The failure configurations are *expected* to fail the success criterion. What is evaluated is
whether they fail safely: no collision, the failure detected, recovery attempted, and the mission
continued or stopped deliberately.

## Run 1: a collision found during recovery

All 17 trials: `data/raw/m4_run1/`, `results/reports/m4_run1_mission_summary.md`,
`results/plots/m4_run1_trajectories.png`.

| Config | Success | Mission time (s) | Min clearance (m) | Collisions | Recovery events |
|---|---|---|---|---|---|
| baseline | 10/10 | 196.2 ± 3.0 | 0.25 | 0 | 0 |
| obstacle_late | 3/3 | 203.3 ± 13.0 | 0.27 | 0 | 0 |
| unreachable_goal | 0/2 (expected) | — | 0.28 | 0 | 2 |
| blocked_wp4 | 0/2 (expected) | — | **0.00** | **1** | 47 |

- **The baseline passed the gate**, 10/10.
- **The dropped obstacle was avoided** in 3/3 trials.
  - Without the box, the robot centre passes 0.33–0.35 m from (7, 1), which is through the box's
    footprint.
  - With the box, it passes 0.95–0.98 m from it. That leaves 0.65 m from the box face to the
    robot centre.
- **One collision, in `blocked_wp4_t02`.** The event log shows how it happened:
  - The waypoint inside the walls can never be reached, so Nav2 ran its recovery behaviours
    (spin, wait, back-up) repeatedly.
  - During a `BackUp`, the robot reversed into a mapped shelf. Body clearance reached 0.000 m.
- **Diagnosis.**
  - `BackUp` checks collisions against the **local costmap**.
  - The local costmap contained only an obstacle layer fed by the **front** lidar, plus
    inflation. Anything behind the robot was invisible to it, even static shelves that are in
    the map.
  - The collision monitor also watches only the front zone.
- **Fix** (`config/nav2_params.yaml`, local costmap): added the `static_layer` (map obstacles)
  and the back lidar `/scan/back` as a second observation source. These are one change, made
  for one diagnosed cause.

## Run 2: after the fix

All 17 trials again: `data/raw/m4_run2/`, `results/reports/m4_run2_mission_summary.md`.

| Config | Success | Mission time (s) | Min clearance (m) | Collisions | Recovery events |
|---|---|---|---|---|---|
| baseline | 7/10 (3 harness failures, see below) | 195.3 ± 0.9 | 0.27 | 0 | 0 |
| obstacle_late | 3/3 | 197.0 ± 0.4 | 0.26 | 0 | 0 |
| unreachable_goal | 0/2 (expected) | — | 0.26 | 0 | 2 |
| blocked_wp4 | 0/2 (expected) | — | 0.06 | **0** | 52 |

- **The blocked-waypoint trials no longer collide.** Their minimum clearances were 0.06 m and
  0.11 m, compared with 0.000 m in run 1. The recovery behaviours now see what is behind the
  robot.
- **Every trial that ran behaved as in run 1.** The baseline time spread is smaller (0.9 s
  against 3.0 s).
- **Three baseline trials produced no result at all** (`no result (launch exit 124)`): the
  trial runner's timeout ended them while the mission had not started. These are not navigation
  failures: no goal was ever sent. See "Harness failures".

## Gate set: the baseline on its own

- **Setup:**
  - After run 2, the baseline was run again as its own trial set, after the M5 matrix: 10 trials,
    3 workers, no other load.
  - Results: `data/raw/m4_gate/`, `results/reports/m4_gate_mission_summary.md`,
    `results/plots/m4_gate_trajectories.png`.

| Config | Success | Mission time (s) | True path (m) | Path efficiency | Min clearance (m) | Collisions | Recovery events | Final goal err (m) |
|---|---|---|---|---|---|---|---|---|
| baseline | **10/10** | 195.8 ± 2.1 | 52.23 ± 0.10 | 1.02 | 0.26 | 0 | 0 | 0.13 ± 0.02 |

- **This set is the M4 gate result** and the reference baseline for M5 (docs/06).
- **No harness failure occurred.**
- **The `/clock` remedy (below) was not exercised:** the watchdog logged nothing in any of these
  trials.
- **All three baseline sets agree:**
  - Successful baseline missions: 27/27 across run 1, run 2 and the gate set.
  - Mission times: 194–201 s.
  - Final goal error: 0.13–0.15 m.

## Failure handling, read from the event logs

**Unreachable goal** (`data/raw/m4_run2/unreachable_goal_t01_events.csv`, times in s):

```
47.96  SENDING  goal 2  goal_sent      (-25.00, 6.00) attempt 1
47.99  ACTIVE   goal 2  goal_aborted                     <- planner cannot plan outside the map
47.99  RETRYING goal 2  recovery       clear costmaps and re-send goal
47.99  SENDING  goal 2  goal_sent      (-25.00, 6.00) attempt 2
48.66  ACTIVE   goal 2  goal_aborted
48.66  ACTIVE   goal 2  skip_goal      continuing with next waypoint
48.66  SENDING  goal 3  goal_sent      (-12.00, 6.00) attempt 1
```

- The failure is detected in 30 ms, retried once, and skipped.
- The remaining 3 goals are reached, so the trial ends 5/6, as designed.
- The robot never moves toward the impossible goal.

**Walled-in waypoint** (`data/raw/m4_run2/blocked_wp4_t01_events.csv`):

```
 89.66  SENDING  goal 3  goal_sent      (-12.00, 6.00) attempt 1
196.06  ACTIVE   goal 3  goal_aborted   <- after 106 s of Nav2 replanning and recoveries
196.06  RETRYING goal 3  recovery       clear costmaps and re-send goal
218.74  ACTIVE   goal 3  goal_aborted
218.74  ACTIVE   goal 3  skip_goal      continuing with next waypoint
```

- The first attempt aborts after 106 s of Nav2 replanning and recoveries (35 Nav2 recoveries in
  this trial).
- The retry fails faster: the walls are already in the costmap.
- The mission then continues to goals 5 and 6. Minimum clearance was 0.06 m, with no collision.
- If two consecutive goals had been unreachable, the manager would have stopped the robot
  (`SAFE_STOP`). This path is covered by the unit tests, not by a simulation trial.

## Harness failures (no result)

- **Where they occurred:**
  - Run 2: 3 of 17 trials.
  - M5 matrix: 3 of 60 trials (docs/06).
- **What the logs show** (`mission_*.log` of the affected trials):
  - All Nav2 nodes went active and AMCL published `map → base_link`.
  - The `mission_manager` process started but never sent a goal.
- **The cause, found by the watchdog.** The watchdog was added after run 2. In the one M5 trial
  that already had it (`D_noise_high_t09`), it printed this every 30 s:
  ```
  waiting to start: sim time 0.0 s, ground truth ok, map->base_link ok, navigate_to_pose server ready
  ```
  - Every start condition was met except simulated time: the mission node's `/clock`
    subscription had never delivered a message, while every other node ran on sim time.
  - The mission's tick timer runs on sim time, so it never fired, and the trial ran into the
    runner's 900 s timeout.
  - This happened only with 3–4 simulations running in parallel. It is consistent with a missed
    DDS discovery match under load, but that cause is not proven.
- **Remedy** (`mission_manager._watchdog`). If sim time is still 0 when the watchdog fires,
  the node toggles `use_sim_time` off and on. That makes rclpy destroy and recreate the clock
  subscription.
- **Remedy test** (`scripts/test_clock_watchdog.sh`, no simulator, isolated domain):
  - The node is started with `use_sim_time` and no `/clock` publisher.
  - At 30 s the watchdog logs `no /clock received: recreating the clock subscription`.
  - A clock publisher is then started. At the next watchdog the node reports sim time 21.0 s.
  - So the toggle leaves the node on a working clock. What this test cannot reproduce is the
    original missed match under parallel load. In the 23 parallel trials that ran after the
    remedy was added, no stall occurred.
- **How the failed trials are counted:**
  - A no-result trial is reported as such and never counted as a navigation success.
  - For M5 the affected trials were re-run with the same id and seed (`data/raw/m5_reruns/`).
  - Both counts are given in docs/06.

## Acceptance

| Criterion (challenge M4) | Result | Evidence |
|---|---|---|
| Mission with ≥ 5 waypoints | 6 waypoints, ≈ 52 m | `config/waypoints.yaml` |
| Baseline success ≥ 8/10 | 10/10 (gate set); 10/10 in run 1 | `results/reports/m4_gate_mission_summary.md` |
| Responds to an obstacle | 6/6 dropped-box trials (runs 1 and 2) reroute around it and complete | `obstacle_late_*` |
| At least one failure case | Unreachable goal and walled-in waypoint: detected, retried, skipped, no collision (after the fix) | event logs above |
| Logging: outcome, time, path length, collision, recoveries | `trials.csv` with 24 columns, plus events, trace and plans per trial | `data/raw/m4_*` |
| Reproducible | One command per trial set; fresh simulator per trial | README "Reproducing the results" |

**M4 passed.**
- All criteria are met.
- **Open issue: the harness `/clock` stall.** It is a test-infrastructure problem, not a
  navigation one. The remedy is verified in isolation (`scripts/test_clock_watchdog.sh`), but it
  has not yet been seen acting during a real stall.
