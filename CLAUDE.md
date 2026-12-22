# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

ROS 1 Noetic + Gazebo 11 workspace for multi-robot exploration, companion code of "Communication-Constrained
Multi-Robot Exploration with Intermittent Rendezvous" (da Silva, Chaimowicz, Silva, Hsieh, IROS 2024) and of its
ICAR 2025 follow-up. Robots explore frontiers on their own and meet at scheduled times ("agreements") to share maps.
It holds the Gazebo proof of concept (Section V of the IROS paper); the discrete simulator behind Table I and
Figs. 6-8 (city maps, base-station and relay baselines) and the paper's genetic-algorithm planner are not included.

## Build and run

`src/` is a catkin workspace (`catkin build` at the repository root). Upstream workflow (needs a desktop, tmux and
gnome-terminal): `python3 rendezvous_plan_generator/RendezvousMILP.py 3 5 30 2 5 1.0 10.0` (optional, rewrites
`src/multirobotexploration/config/rendezvous_plan.yaml`), `src/scripts/demo.sh`, `src/scripts/spawn_robot.sh`,
`src/scripts/start_exploration.sh <bag name>`. The policy is the `method` variable in `spawn_robot.sh`
(`silva_2024`, `silva_2025`, `priority_allocation`, `randomized_social_welfare`, `yamauchi_1999`); the argument of
`start_exploration.sh` only names the bag.

## Architecture

- `src/multirobotsimulations`: Pioneer 3AT models (360-degree GPU lidar, 4 depth cameras), messages, launch files
  that start Gazebo, the robots and RViz (`sandbox.launch`, `large_map.launch`).
- `src/multirobotexploration`: one node per function, all under `/robot_<id>/`; started by
  `launch/exploration_stack_bringup.launch` (once per robot).
  - `source/policies/Alysson2024Node.cpp`: the IROS 2024 policy, a 1 Hz state machine (explore, go to rendezvous,
    wait, consensus robot picks the next location, continue); hard limit of 30 min.
  - `source/common/RendezvousPlan.cpp`: agreement matrix K (who meets) and steps matrix W (seconds to explore before).
  - `source/communication/MockCommunicationModelNode.cpp`: who is within `comm_dist` of whom.
  - `source/map/*`: map merging when robots get in range, inflated configuration space, global map for statistics.
  - `source/frontier/FrontierDiscoveryNode.cpp`: frontier clusters with cost, value and utility.
  - Mapping is octomap_server on the lidar with poses from the simulator's odometry (static map -> odom transform);
    `gmapping.launch` exists but is not included by the stack.
- `src/navigation`, `src/laserscan_to_pointcloud`: vendored third-party packages; navigation is move_base with
  teb_local_planner.
- `rendezvous_plan_generator/`: MILP planner (python-mip/CBC) of the follow-up paper.
- `gazebo_resources/`: worlds and heightmaps. `sandbox.world` also needs `construction_barrel` and `starting_pen`
  from the public Gazebo model database.

## Docker (added for replication)

- `Dockerfile`: Noetic, dependencies, the two Gazebo models, VirtualGL (GPU rendering without an X server), workspace build.
- `docker/run_demo.sh`: `TRIALS` missions of `METHOD`; one roslaunch for the simulation, one per robot.
- `docker/sandbox_headless.launch`: `sandbox.launch` without gzclient and RViz.
- `docker/monitor.py`: starts the mission, measures agreements and coverage, writes JSON/CSV/PNG, prints the verdict.

Build and run commands and all environment variables are in the `Dockerfile` header.
