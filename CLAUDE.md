# CLAUDE.md

Guidance for Claude Code when working in this repository.

## What this is

ROS 1 Noetic (C++14) planner for quadruped robots with motion anisotropy, "Agile and Safe Trajectory Planning for Quadruped
Navigation with Motion Anisotropy Awareness" (IROS 2024, arXiv 2403.10101). The repository holds the planner only. The NMPC-WBC
controller and the Gazebo model are in the authors' fork `ZWT006/legged_control`, branch `tracking`.

Branches: `release` (default, the paper's code), `master` (more launch files, notes in Chinese), `develop` (planned trajectories
in `fast_navigation/traj`, one recorded run in `fast_navigation/datas`).

## Packages

- `lazykinoprm`: 2D obstacle, inflated ("fat") and distance maps from a point cloud (`updataObsMap`); lazy kinodynamic PRM with A*
  over random samples (`LazyKinoPRM::search`, returns **false** on success).
- `nontrajopt`: polynomial trajectories (order 7, x/y/yaw per segment). `OSQPSolveDiv` is the waypoint QP; `NLoptSolve` is the
  nonlinear optimisation (NLopt MMA, 0.1 s limit) with smoothness, obstacle, dynamics, time and velocity-ellipse costs.
- `fast_navigation`: `swift_planner_node` (10 Hz loop: collision check, replan, optimise 5 segments ahead, publish `/nav_seq`),
  `fake_robot` (moves to the second pose of `/nav_seq_vis`), `pub_goalpose`, `planning_test`.
- `grid_path_searcher`: `image_map` turns `map/*.png` (1 px = 1 cm, frame at the image centre) into global and local point clouds.
- `rviz_plugins`, `waypoint_generator`: third-party tools for goals in RViz.

Topics: odometry `/ground_truth/state`, goal `/goal_pose` (`nav_msgs/Path`, one pose), map `/image_map/local_map`, output `/nav_seq`
(x, y, yaw in `position`; velocities and time step in `orientation`).

## Things to know

- When four searches in a row give a colliding smoothed path, the planner prints `Your can reset goal` and waits for a new goal.
- The planner writes its result files to `fast_navigation/datas/`, which the release does not contain (`mkdir` it).
- `matplotlibcpp.h` is needed by two test programs and is not in the README.
- `planner/persuit_factor` slows the tracked trajectory: 0.8 in the release launch file, 0.6 in the corridor launch file.

## Docker (replication)

- `Dockerfile`: planner only; `docker run` closes the loop with `fake_robot` on the corridor map (`docker/run_demo.sh`).
- `docker/Dockerfile.gazebo`: adds OCS2 and the authors' legged_control fork; Unitree A1 in Gazebo (`docker/run_gazebo.sh`).
- `docker/monitor.py` sends the goal, records the odometry and computes the numbers of Table I; `docker/summary.py` prints the table.
- The build downloads one corridor launch file of this repository and `devices.xacro` of legged_control by commit; no git history is needed.
- With the paper's speeds (1.5 m/s) about 98 % of the smoothed paths are refused by `isDynamicFeasible` (`pa_max` 2.8 m/s2), printed as
  `OSQP failed`; the robot waits meanwhile. With `-e VREF=1.2 -e WREF=1.2` a third is accepted.
