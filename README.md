# ginger

`ginger` is a standalone UAV simulation bundle for ROS + PX4 + Gazebo Classic.
It packages perception scenes, indoor/outdoor worlds, FAST-LIO + EGO-Planner
launches, multi-UAV formation flight, and Gazebo aerobatic flight experiments.

## What Is Included

- `uav_sim_platform/`: the ROS package with launch files, models, worlds,
  scripts, configs, and docs.
- `worlds/`: flat world-file copy used by the deploy script for compatibility.
- `deploy_ginger.sh`: one-command installer that places the package under the
  catkin workspace and creates the `ginger` terminal shortcut.
- `fastlio_ego_files/`: helper launch/config files for FAST-LIO + EGO-Planner.
- `files/`: migration notes and utility scripts.

## Main Features

- Single-UAV PX4 SITL simulation with D435-style cameras, IMU, and Mid-360-style
  point cloud topics.
- Indoor and outdoor Gazebo worlds including office, warehouse, maze, forest,
  farmland, construction, inspection, urban, and obstacle scenes.
- Outdoor grass-field swarm scenario with multi-PX4 SITL and formation control.
- 15-UAV formation support through `formation_patterns.yaml`,
  `multi_sitl.sh`, and `formation_control.py`.
- Aerobatic-Planner-style Gazebo migration with SO3 replay and PX4 attitude
  target execution for loop, flip, split-S, roll, and gate-course trajectories.
- FAST-LIO + EGO-Planner integration launch files for obstacle-aware flight.

## Quick Start

```bash
cd ~/catkin_ws/src
git clone https://github.com/Memow-eng/ginger.git
cd ginger
bash deploy_ginger.sh

cd ~/catkin_ws
catkin build uav_sim_platform
source devel/setup.bash
```

Open a new terminal after deployment, then run:

```bash
ginger list
ginger urban
ginger formation_grass 15
ginger aerobatic_so3
ginger aerobatic_tune 4.0
ginger aerobatic gate_course 4.0
```

## Useful Commands

```bash
# Gazebo-only scene
ginger indoor_maze gz

# FAST-LIO + EGO-Planner
ginger ego
ginger ego white 1.5

# Outdoor grass swarm, starts SITL and formation controller
ginger formation_grass 15

# Split swarm startup and controller into two terminals
ginger formation 15
ginger formation_ctrl 15

# Runtime formation switch
rostopic pub /formation/pattern std_msgs/String "data: 'circle'" -1
```

## Documentation

- [Simulation overview](GINGER_SIMULATIONS.md)
- [uav_sim_platform README](uav_sim_platform/README.md)
- [Swarm formation](uav_sim_platform/docs/SWARM_FORMATION.md)
- [Aerobatic migration](uav_sim_platform/docs/AEROBATIC_MIGRATION.md)
- [FAST-LIO + EGO strategy](FASTLIO_EGO_STRATEGY.md)

## Notes

This repository contains simulation assets and helper scripts. PX4, ROS Noetic,
Gazebo Classic, MAVROS, FAST-LIO, and EGO-Planner are expected to be installed
in the local catkin/PX4 environment when using the full flight workflows.
