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

1. M0 — workspace and ROS 2 observability
2. M1 — robot model, kinematics, and simulation
3. M2 — wheel velocity P/PI/PID characterization
4. M3 — mapping, localization, and planning
5. M4 — autonomous waypoint mission and recovery
6. M5 — controlled experiments and final demonstration

Do not mark a milestone complete until its acceptance criteria and evidence are
saved. Record failures as well as successes.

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
```

Inspect the running system with `scripts/inspect_system.sh`.

