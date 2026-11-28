<a name="top"></a>

# Autonomous Courier Challenge

[![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/docs/harmonic)
[![Nav2](https://img.shields.io/badge/Nav2-1.3-2E86C1)](https://docs.nav2.org/)
[![OS](https://img.shields.io/badge/OS-Ubuntu_24.04-E95420?logo=ubuntu&logoColor=white)](docs/00_environment.md)
[![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)](docs/00_environment.md)
[![Tests](https://img.shields.io/badge/colcon_test-29_passed-brightgreen)](ros2_ws/src/courier_bringup/test)
[![Milestones](https://img.shields.io/badge/milestones-M0--M5_passed-brightgreen)](#-milestones)

A differential-drive courier robot, built milestone by milestone in ROS 2 and Gazebo. It maps an
indoor warehouse, localizes in the map, drives a six-goal delivery route, reacts to obstacles, and
records every run as data.

📑 Every number in this repository comes from a real simulation run, and failures are recorded
alongside successes. Start with the [architecture and technical defense](docs/07_architecture.md).

![RViz view of the robot navigating the warehouse map](results/plots/m3_rviz.png)

## Table of Contents

- [About](#-about)
- [Demo](#-demo)
- [Foxglove replay](#-foxglove-replay)
- [Quickstart](#-quickstart)
- [Architecture](#-architecture)
- [Milestones](#-milestones)
- [Results](#-results)
- [Reproducing the results](#-reproducing-the-results)
- [Repository layout](#-repository-layout)
- [Documentation](#-documentation)
- [Troubleshooting](#-troubleshooting)
- [Submission checklist](#-submission-checklist)

## 🚀 About

- **Robot and world:** the Tugbot differential-drive platform in the Gazebo Fuel warehouse world,
  with front, back and omni lidars bridged into ROS 2 by `ros_gz_bridge`.
- **Mapping and localization:** SLAM Toolbox builds the map; AMCL localizes on a 2D scan derived
  from the omni lidar point cloud by our `cloud_to_scan` node.
- **Navigation:** Nav2 with the NavFn planner, Regulated Pure Pursuit controller and a collision
  monitor that slows the robot when something is close ahead.
- **Mission:** our `mission_manager` drives six waypoints through the `NavigateToPose` action,
  retries or skips failed goals, stops safely on repeated failure, and logs each trial to CSV.
- **Control:** a wheel-speed P/PI/PID loop (`wheel_pid`) tuned and compared in M2.
- **Experiments:** a parallel trial runner that isolates every trial in its own Gazebo partition
  and ROS domain, used for the M4 gate set and the five M5 experiments.

## 🎬 Demo

Both videos are captured window by window (terminal and RViz only, never the whole screen). Click
a thumbnail to watch on YouTube.

|Ground-up run: clone, build, launch, mission (84 s)|One mission in RViz (50 s, 4x speed)|
|:-:|:-:|
|[![Ground-up demo: clone, build, launch and run the courier mission](https://img.youtube.com/vi/takO3kDw5lE/hqdefault.jpg)](https://youtu.be/takO3kDw5lE)|[![Courier mission in RViz with an obstacle dropped onto the route](https://img.youtube.com/vi/L2wcketPHs0/hqdefault.jpg)](https://youtu.be/L2wcketPHs0)|
|A fresh terminal clones the repository, builds it, launches the stack with `scripts/sim_up.sh mission rviz:=true`, drops a box onto leg 2 from a second pane, and prints the trial result: 6/6 goals, 204.6 s, no collision. Typing plays in real time and waiting is sped up 4–8x. Recorded by `scripts/record_demo_full.sh` in a nested Xephyr desktop; data in `data/raw/demo_full/`.|One full mission (6/6 goals, 196 s) with the same box dropped onto leg 2. Recorded from the RViz window by `scripts/record_demo.sh`; data in `data/raw/demo/`.|

## 🦊 Foxglove replay

One mission is also published as an MCAP bag, together with a Foxglove layout, so it can be
replayed and inspected frame by frame without building the workspace or running the simulator.

| File | Where |
|---|---|
|`courier_mission.mcap` (49 MB, 198 s, 98 798 messages)|[Latest release](https://github.com/thatsyogeshjjr/autonomous-courier-challenge/releases/latest) ([direct download](https://github.com/thatsyogeshjjr/autonomous-courier-challenge/releases/latest/download/courier_mission.mcap))|
|`foxglove_layout.json`|[`ros2_ws/src/courier_bringup/config/foxglove_layout.json`](ros2_ws/src/courier_bringup/config/foxglove_layout.json)|

**Open it**

1. Install [Foxglove](https://foxglove.dev/download) (desktop app, or the web app at
   app.foxglove.dev). Both need a free Foxglove account.
2. **Open local file(s)** and pick `courier_mission.mcap`.
3. In the layout menu (top right), **Import from file...** and pick `foxglove_layout.json`.

**What the layout shows**

| Panel | Content |
|---|---|
|3D, map frame|Saved map, local costmap, front lidar scan, AMCL pose with covariance and particle cloud, global plan (green), robot footprint|
|Commanded velocity|`/cmd_vel` linear x (m/s) and angular z (rad/s)|
|Distances (m)|Straight-line distance from the AMCL pose to the current goal, closest front lidar return, AMCL position error against the Gazebo ground truth|
|Mission manager log|`/rosout` filtered to `mission_manager`: each goal sent, its result, and the trial summary|

The three distance series are computed in Foxglove by short user scripts stored in the layout,
from recorded topics only. The goal comes from the mission manager's `goal <i>: (<x>, <y>)` log
line. Ground truth is used for evaluation only, with the same map offset as
[`eval_utils.py`](ros2_ws/src/courier_bringup/courier_bringup/eval_utils.py).

**The recorded run:** the baseline 6-goal mission with a box dropped onto leg 2 after goal 1 is
sent. Result from the mission manager: 6/6 goals, 196.8 s, 52.5 m driven, minimum clearance
0.285 m, no collision.

**Record your own** (three terminals, each with the workspace sourced):

```bash
# 1: simulator, Nav2 and the mission
scripts/sim_up.sh mission obstacles:=late:route_block trial_id:=foxglove log_dir:=data/raw/foxglove
# 2: once the mission manager logs "goal 0"; Ctrl-C after "trial foxglove finished"
ros2 bag record -s mcap -o courier_mission /clock /tf /tf_static /map /local_costmap/costmap \
  /scan/front /scan/omni_2d /particle_cloud /plan /local_costmap/published_footprint \
  /cmd_vel /odom /amcl_pose /ground_truth/pose /rosout
# 3: once it logs "goal 1"
python3 scripts/spawn_obstacles.py --set route_block
```

The `navigate_to_pose` action topics are left out on purpose: rosbag2 on Jazzy records them
without a message schema, and Foxglove cannot decode them. That is why the distance to the goal
is rebuilt from the log line instead of the action feedback.

## ⚡ Quickstart

Tested on Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic (exact versions in
[`docs/00_environment.md`](docs/00_environment.md)). Install the Jazzy packages, then build:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox
pip install numpy matplotlib pyyaml        # analysis scripts

source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --symlink-install && cd ..
source ros2_ws/install/setup.bash
```

One command starts the headless simulator and a stack (run from the repository root):

```bash
scripts/sim_up.sh bridge             # simulator + Gazebo<->ROS bridge (M0-M2)
scripts/sim_up.sh mapping            # + SLAM Toolbox (M3 mapping)
scripts/sim_up.sh nav                # + map server, AMCL, Nav2 on maps/courier_map.yaml (M3)
scripts/sim_up.sh nav rviz:=true     # same, with RViz (config/nav.rviz)
scripts/sim_up.sh mission            # + the mission manager: drives the 6-goal route once (M4)
```

Inspect the running system with `scripts/inspect_system.sh`, and stop everything with
`scripts/stop_sim.sh`. The world pulls the Tugbot and warehouse models from Gazebo Fuel on first
launch, so the first start needs network access and can take a minute.

## 🏗 Architecture

One navigation goal, from the mission manager to the wheels and back through the sensors. Each
component is explained, with its parameters and failure modes, in
[`docs/07_architecture.md`](docs/07_architecture.md).

![Data flow from the mission manager through Nav2 to Gazebo and back through the sensors](docs/diagrams/architecture_dataflow.png)

## 🧭 Milestones

Each milestone is a gate: it is marked passed only once its acceptance criteria and evidence are
saved.

![Milestones M0 to M5](docs/diagrams/milestones.png)

|Milestone|Document|Status|
|:-|:-|:-|
|M0: workspace and ROS 2 observability|[`docs/01_m0_observability.md`](docs/01_m0_observability.md)|passed|
|M1: robot model, kinematics, simulation|[`docs/02_m1_kinematics.md`](docs/02_m1_kinematics.md)|passed|
|M2: wheel-speed P/PI/PID|[`docs/03_m2_pid.md`](docs/03_m2_pid.md)|passed (after the tuning re-test)|
|M3: mapping, localization, planning|[`docs/04_m3_localization_planning.md`](docs/04_m3_localization_planning.md)|passed (after two controlled changes)|
|M4: waypoint mission and recovery|[`docs/05_m4_mission.md`](docs/05_m4_mission.md)|passed (gate set 10/10; one collision found and fixed)|
|M5: controlled experiments|[`docs/06_m5_experiments.md`](docs/06_m5_experiments.md)|passed: experiments A–E complete, demo recorded|
|Architecture and technical defense|[`docs/07_architecture.md`](docs/07_architecture.md)|complete|

## 📊 Results

Headline numbers, each a mean ± sample standard deviation over 10 full missions unless noted.
The full tables are in [`results/reports/m5_tables.md`](results/reports/m5_tables.md).

|Experiment|Finding|
|:-|:-|
|M4 gate set (baseline)|10/10 missions succeeded in 195.8 ± 2.1 s, final goal error 0.133 ± 0.019 m, no collisions|
|A: P / PI / PID|PI (kp 0.5, ki 1.0) selected: tracking RMSE 1.30 % of command, versus 1.38 % for P and 5.06 % for PID|
|B: maximum speed|0.2 / 0.3 / 0.5 m/s gave 281.4 / 195.8 / 126.0 s, all 10/10, path tracking error unchanged|
|C: global planner|NavFn, NavFn A\*, Smac 2D and Theta\* all planned 60/60 legs; routes 52.97–53.70 m|
|D: odometry noise|10/10 at both noise levels; AMCL absorbed the drift, final goal error unchanged|
|E: obstacle density|10/10 with four boxes on the route: +3.5 s mission time, no collisions|

## 🔁 Reproducing the results

Each command starts fresh simulators, so it can be run from a clean shell. All results land in
`data/raw/` and are turned into tables and plots by the `analyze_*` scripts.

|What|Command|Analysis|
|:-|:-|:-|
|M1 kinematic check|`scripts/run_m1_kinematics.sh`|`scripts/analyze_m1.py`|
|M2 step tests (first pass)|`scripts/run_m2_pid.sh`|`scripts/analyze_m2.py`|
|M2 tuning and windup|`python3 scripts/run_m2_tuning.py --workers 2`|`scripts/analyze_m2_tuning.py`|
|M3 map|`scripts/run_m3_mapping.sh omni_seed1 600 1`|`scripts/map_coverage.py`|
|M3 localization|`scripts/run_m3_localization.sh <label> [params] [map]`|`scripts/analyze_m3.py`|
|M3 obstacle check|`scripts/sim_up.sh nav`, then `python3 scripts/obstacle_check.py`|(prints and writes CSV)|
|**M4 baseline (reviewer test)**|`python3 scripts/run_experiment.py --matrix ros2_ws/src/courier_bringup/config/m4_trials.yaml --data-dir $PWD/data/raw/m4_gate --only baseline`|`scripts/analyze_m4.py data/raw/m4_gate m4_gate`|
|M5 matrix (tests B, D, E)|`python3 scripts/run_experiment.py --workers 3`|`scripts/analyze_m5.py`|
|M5 test C (planners)|`scripts/run_planner_benchmark.sh 10`|`scripts/analyze_m5.py`|

`run_experiment.py` runs trials in parallel. Every trial gets its own Gazebo partition
(`GZ_PARTITION`) and ROS domain (`ROS_DOMAIN_ID`) and is cleaned up by process group, so parallel
trials never see each other. A mission trial takes about 200 s of simulated time, roughly 4
minutes of wall-clock time including startup.

![Parallel trial pipeline from experiments.yaml to results](docs/diagrams/trial_pipeline.png)

## 📦 Repository layout

|Path|What it holds|
|:-|:-|
|[`docs/`](docs)|Environment record and one document per milestone (`00`–`07`), with evidence in `docs/evidence/`|
|[`docs/diagrams/`](docs/diagrams)|Graphviz sources (`.dot`) and rendered PNGs of every diagram; regenerate with `scripts/render_diagrams.sh`|
|[`ros2_ws/src/courier_bringup/`](ros2_ws/src/courier_bringup)|The ROS 2 package: nodes, launch files, tests|
|[`ros2_ws/src/courier_bringup/config/`](ros2_ws/src/courier_bringup/config)|Bridge, SLAM, Nav2, waypoint, obstacle and experiment parameters; RViz and Foxglove layouts|
|[`ros2_ws/src/courier_bringup/launch/`](ros2_ws/src/courier_bringup/launch)|Launch entry points: bridge, sensors, mapping, nav, mission|
|[`worlds/`](worlds), [`maps/`](maps)|Gazebo worlds and the saved map|
|[`scripts/`](scripts)|Simulator control, trial runners and analysis|
|[`data/raw/`](data/raw)|Unmodified trial data, one folder per milestone or experiment|
|[`data/legacy/`](data/legacy)|Early exploratory artifacts kept for reference|
|[`results/`](results)|Plots, report tables and the demo video files|

The nodes in `courier_bringup`:

|Node|What it does|
|:-|:-|
|`mission_manager`|Waypoint state machine over `NavigateToPose`, retries, safe stop, per-trial CSV logging|
|`cloud_to_scan`|Flattens the omni lidar point cloud into a 2D scan for AMCL|
|`wheel_pid`|Per-wheel P/PI/PID speed loop (M2)|
|`odom_noise`|Adds seeded Gaussian drift to odometry for experiment D|
|`square_trajectory`|Open-loop square drive for the M1 kinematic check|

## 📚 Documentation

### Setup and observability

[`docs/00_environment.md`](docs/00_environment.md) records the exact OS, ROS and Gazebo versions.
[`docs/01_m0_observability.md`](docs/01_m0_observability.md) shows the topics, TF tree and
introspection commands.

### Control and navigation

[`docs/02_m1_kinematics.md`](docs/02_m1_kinematics.md) checks commanded against measured motion,
[`docs/03_m2_pid.md`](docs/03_m2_pid.md) compares the wheel controllers, and
[`docs/04_m3_localization_planning.md`](docs/04_m3_localization_planning.md) covers the map,
localization accuracy, obstacle detection and frames.

### Missions and experiments

[`docs/05_m4_mission.md`](docs/05_m4_mission.md) explains the mission manager and how each failure
was read from the event logs. [`docs/06_m5_experiments.md`](docs/06_m5_experiments.md) gives the
method, results and limits of experiments A–E.

### Technical defense

[`docs/07_architecture.md`](docs/07_architecture.md) traces a goal through every layer and links
each claim to the data that measures it.

## 🛠 Troubleshooting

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

## ✅ Submission checklist

- [x] Version-controlled ROS 2 workspace with documented dependencies (this README, `docs/00`)
- [x] Robot description, Gazebo world, sensors and launch files (`worlds/`, `launch/`, `docs/02`)
- [x] Topic, TF and odometry verification (`docs/01`, `docs/02`, `docs/evidence/`)
- [x] P/PI/PID comparison and tuning plots (`docs/03`, `results/plots/m2_*`)
- [x] Saved map, localization configuration, Nav2 parameters, RViz setup (`maps/`, `config/`, `docs/04`)
- [x] Waypoint mission manager and obstacle/failure test evidence (`docs/05`)
- [x] Raw trial data, analysis scripts, performance summary (`data/raw/`, `scripts/`, `docs/06`)
- [x] One reproducible launch procedure and troubleshooting notes (above)
- [x] Demonstration videos ([Demo](#-demo)): the [ground-up run](https://youtu.be/takO3kDw5lE)
      from clone to trial result, and [one mission in RViz](https://youtu.be/L2wcketPHs0)
- [x] Final technical explanation (`docs/07_architecture.md`)

[Back to top](#top)
