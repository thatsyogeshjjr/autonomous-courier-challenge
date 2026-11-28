# Autonomous Courier Challenge

A milestone-gated ROS 2 and Gazebo experiment for a differential-drive robot
that maps an indoor environment, navigates to at least five waypoints, responds
to obstacles, and records quantitative performance.

## Planned stack

- ROS 2 and a compatible Gazebo release
- Nav2 for planning, local control, and navigation behaviors
- SLAM Toolbox for mapping (where supported by the selected ROS distribution)
- ros2_control / diff-drive controller where compatible with the chosen simulator
- Python analysis scripts for repeatable trials

Verify the installed OS, ROS distribution, Gazebo version, and package compatibility
before installing dependencies. Do not replace a working ROS installation merely
to match a suggested version.

## Repository layout

- `docs/`: environment record and one document per milestone (`00`–`07`)
- `ros2_ws/src/courier_bringup/config/`: bridge, SLAM, Nav2 and mission parameters
- `ros2_ws/src/courier_bringup/launch/`: launch entry points
- `worlds/`: Gazebo worlds
- `maps/`: saved maps
- `data/raw/`: unmodified trial data, one folder per milestone
- `data/legacy/`: early exploratory artifacts kept for reference
- `results/`: plots and reports
- `scripts/`: data collection and analysis helpers
- `ros2_ws/src/`: ROS 2 packages

## Milestones

| Milestone | Document | Status |
|---|---|---|
| M0: workspace and ROS 2 observability | `docs/01_m0_observability.md` | passed |
| M1: robot model, kinematics, simulation | `docs/02_m1_kinematics.md` | passed |
| M2: wheel-speed P/PI/PID | `docs/03_m2_pid.md` | passed (after the tuning re-test) |
| M3: mapping, localization, planning | `docs/04_m3_localization_planning.md` | passed (after two controlled changes) |
| M4: waypoint mission and recovery | `docs/05_m4_mission.md` | passed (gate set 10/10; one collision found and fixed) |
| M5: controlled experiments | `docs/06_m5_experiments.md` | passed: experiments A–E complete, demo recorded |
| Architecture and technical defense | `docs/07_architecture.md` | |

A milestone is not marked complete until its acceptance criteria and evidence are saved. Failures
are recorded alongside successes, including failed first attempts.

## Initial setup

Tested on Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic (exact versions in
`docs/00_environment.md`). Required Jazzy packages: `ros-jazzy-ros-gz`,
`ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`, `ros-jazzy-slam-toolbox`.
Python analysis uses `numpy`, `matplotlib` and `pyyaml`.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --symlink-install && cd ..
source ros2_ws/install/setup.bash
```

The world pulls the Tugbot and warehouse models from Gazebo Fuel on first launch,
so the first start needs network access and can take a minute.

## Launching

One command starts the headless simulator and a stack (run from the repository root):

```bash
scripts/sim_up.sh bridge    # simulator + Gazebo<->ROS bridge (M0-M2)
scripts/sim_up.sh mapping   # + SLAM Toolbox (M3 mapping)
scripts/sim_up.sh nav       # + map server, AMCL, Nav2 on maps/courier_map.yaml (M3)
scripts/sim_up.sh nav rviz:=true   # same, with RViz (config/nav.rviz)
scripts/sim_up.sh mission   # + the waypoint mission manager: drives the 6-goal route once (M4)
```

Inspect the running system with `scripts/inspect_system.sh`. Stop everything with
`scripts/stop_sim.sh`.

## Reproducing the results

Each command starts fresh simulators, so it can be run from a clean shell. All results land in
`data/raw/` and are turned into tables and plots by the `analyze_*` scripts.

| What | Command | Analysis |
|---|---|---|
| M1 kinematic check | `scripts/run_m1_kinematics.sh` | `scripts/analyze_m1.py` |
| M2 step tests (first pass) | `scripts/run_m2_pid.sh` | `scripts/analyze_m2.py` |
| M2 tuning and windup | `python3 scripts/run_m2_tuning.py --workers 2` | `scripts/analyze_m2_tuning.py` |
| M3 map | `scripts/run_m3_mapping.sh omni_seed1 600 1` | `scripts/map_coverage.py` |
| M3 localization | `scripts/run_m3_localization.sh <label> [params] [map]` | `scripts/analyze_m3.py` |
| M3 obstacle check | `scripts/sim_up.sh nav`, then `python3 scripts/obstacle_check.py` | (prints and writes CSV) |
| **M4 baseline (reviewer test)** | `python3 scripts/run_experiment.py --matrix ros2_ws/src/courier_bringup/config/m4_trials.yaml --data-dir $PWD/data/raw/m4_gate --only baseline` | `scripts/analyze_m4.py data/raw/m4_gate m4_gate` |
| M5 matrix (tests B, D, E) | `python3 scripts/run_experiment.py --workers 3` | `scripts/analyze_m5.py` |
| M5 test C (planners) | `scripts/run_planner_benchmark.sh 10` | `scripts/analyze_m5.py` |

`run_experiment.py` runs trials in parallel. Every trial gets its own Gazebo partition
(`GZ_PARTITION`) and ROS domain (`ROS_DOMAIN_ID`), and is cleaned up by process group, so
parallel trials never see each other. A mission trial takes about 200 s of simulated time,
roughly 4 minutes of wall-clock time including startup.

## Troubleshooting

- **The first launch hangs at "Fetching".** The world downloads the Tugbot and warehouse models
  from Gazebo Fuel; wait for it to finish once, with network access.
- **`pkill -f` kills your own shell.** Patterns such as `gz sim` also match the shell command that
  contains them. Use `scripts/stop_sim.sh`, which keeps the patterns out of the caller's command
  line.
- **Duplicate scans or doubled topic rates.** Nodes from an earlier launch are still running. Run
  `scripts/stop_sim.sh`, which also stops `cloud_to_scan` and RViz.
- **Nav2 never becomes active.** `nav.launch.py` must be started from the repository root,
  because the default map path is relative. It also needs the simulator running (`/clock`, `/tf`).
- **A mission trial records "no result".** The wall-clock limit (`WALL_TIMEOUT`, default 1500 s)
  expired. The mission manager logs every 30 s which start condition it is still waiting for (sim
  time, ground truth, `map → base_link`, action server); see `$LOG_DIR/mission_<trial>.log`.
- **The simulation is slow.** Camera and point-cloud bridges are lazy. Check with `top` that no
  stale `gz sim` processes remain.

## Submission checklist

- [x] Version-controlled ROS 2 workspace with documented dependencies (this README, `docs/00`)
- [x] Robot description, Gazebo world, sensors and launch files (`worlds/`, `launch/`, `docs/02`)
- [x] Topic, TF and odometry verification (`docs/01`, `docs/02`, `docs/evidence/`)
- [x] P/PI/PID comparison and tuning plots (`docs/03`, `results/plots/m2_*`)
- [x] Saved map, localization configuration, Nav2 parameters, RViz setup (`maps/`, `config/`, `docs/04`)
- [x] Waypoint mission manager and obstacle/failure test evidence (`docs/05`)
- [x] Raw trial data, analysis scripts, performance summary (`data/raw/`, `scripts/`, `docs/06`)
- [x] One reproducible launch procedure and troubleshooting notes (above)
- [x] Demonstration video: `results/demo/courier_demo.mp4` (50 s, 4x speed). One full mission
      (6/6 goals, 196 s) with a box dropped onto leg 2, recorded from the RViz window by
      `scripts/record_demo.sh`; trial log in `data/raw/demo/`.
- [x] Final technical explanation (`docs/07_architecture.md`)

