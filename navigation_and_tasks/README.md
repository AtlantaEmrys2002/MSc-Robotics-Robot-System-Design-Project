# Leo Rover Navigation & Task Scheduling

ROS 2 Jazzy / Ubuntu 24.04 group project: Leo Rover navigation and task scheduling for retrieving coloured objects.

## Contents

| Package | Purpose |
| --- | --- |
| `src/leo_rover_navigation` | SLAM (slam_toolbox) + Nav2 launch files and Leo Rover / A2M12 parameters; no map is loaded in advance |
| `src/leo_task_scheduler` | Task scheduler (explore → fetch a block → bin of the same colour → stop and shut down after the third block; return to the start if not all blocks are found; 20-minute limit), exploration (explore_lite + camera coverage gate), perception bridge (detections → map coordinates → parking pose), mock world |
| `src/leo_task_interfaces` | Shared team interfaces: detection messages, target submission service, bin registration service, arm action |
| `src/third_party/m_explore_ros2` | explore_lite from [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) (BSD), with small changes, see its UPSTREAM.md |

The task scheduler is an independent Python state machine with a ROS 2 adapter. Vision recognises and submits targets; slam_toolbox builds the map online; Nav2 handles motion and obstacle avoidance; the arm performs the actual pick and place and confirms whether it is holding a block.

**Status: builds on the lab ROS 2 Jazzy computer and runs the full mock mission (2026-11-06). Since exploration switched to explore_lite, GitHub Actions builds the packages and runs the full mock mission in a ROS 2 Jazzy container (2026-11-11); all offline tests pass. Not yet tested in Gazebo or on the real robot.**
Navigation parameters are set for the Leo Rover (Jazzy, `/cmd_vel`, `/wheel_odom_with_covariance`) and the RPLIDAR A2M12. Values marked MEASURE (outline, lidar mounting position, etc.) still have to be measured. The block colours are chosen as red, green and blue, but the code does not depend on specific colours; block and bin positions are not preset and are reported by vision at run time.

## Try the scheduling logic without Gazebo

From the repository root:

```bash
pip install pyyaml
PYTHONPATH=src/leo_task_scheduler python3 -m leo_task_scheduler.dry_run
PYTHONPATH=src/leo_task_scheduler python3 -m unittest discover -s tests -v
PYTHONPATH=src/leo_task_scheduler python3 -m unittest tests.test_mock_mission -v   # end-to-end mock only
```

These commands start no ROS and connect to no robot, so they work when the simulation cannot be run. The tests also check that the navigation parameters still match the requirements (see the table below).

## Requirements and navigation parameters

| Requirement | Where | Status |
| --- | --- | --- |
| RQ4.1 No map given in advance | `navigation.launch.py`: slam_toolbox + Nav2 `navigation_launch.py`, no AMCL / map_server | Configured, real robot pending |
| RQ4.2.1 No contact in a gap 100 mm wider than the robot | footprint + 0.02 m padding + inflation | Configured, outline to be measured |
| RQ4.2.2 Stop or go around obstacles on the path | MPPI CostCritic (footprint) + collision_monitor | Configured, real robot pending |
| RQ4.5.1 Recover if it moves less than 5 cm in 30 s | progress_checker + recovery actions of the default behaviour tree | Configured, real robot pending |
| RQ1.2.1 / RQ1.3.1 Object ≤ 250 mm from the arm | perception bridge computes the parking pose (approach.py) + goal checker 0.08 m | Offline tests pass; **geometric margin is small, arm mounting position and podium size need confirming** |
| RQ4.1.1 Search until all three blocks are found | explore_lite (m-explore-ros2) + `explore_coverage` camera coverage gate (see docs/exploration.md); legacy explorer `explorer:=legacy` | Offline mock and Jazzy mock mission pass, real robot pending |
| C2 20-minute limit | scheduler timer `mission_time_limit_sec`, stops when it runs out | Offline tests pass, real robot pending |
| RQ4.4.1 Return to the start if the search ends with blocks missing | coverage gate reports the end of the search → scheduler RETURNING_HOME (`when_search_exhausted: return_home`) | Offline tests pass, real robot pending |
| RQ4.3.1 Bin positions | `~/register_bin`; if not registered, drive to the start area and wait | Done (offline tests) |
| RQ4.4 / RQ4.4.2 / RQ5.2 Stop navigation and shut down after the third block | PLACING → SHUTTING_DOWN (`/system/shutdown`, `shutdown_on_complete: true`) | Offline tests pass, real robot pending |
| RQ2.4 / RQ2.4.1 Retry a failed grasp up to 3 times, search again after a drop | scheduler `max_pick_retries: 3`; blocks given up are listed in `given_up` | Offline tests pass; **the arm must report "gripper empty"** |
| RQ2.1.2 The arm receives positions in the robot frame F_R | scheduler converts to `base_link` with TF before sending | Offline tests pass, integration with Mitesha pending |

## Documentation

- [Task scheduling, interfaces and launch](docs/task-scheduling.md)
- [Navigation getting started](docs/getting-started.md)
- [Navigation and SLAM interfaces](docs/interfaces.md)
- [Searching for blocks: explore_lite + camera coverage](docs/exploration.md)
- [Vision → navigation: perception bridge and detection interface](docs/perception-bridge.md)
- [Verification test procedure (RQ1 / RQ4, for the final traffic-light analysis)](docs/verification.md)
- [Mock mission (the whole flow without a robot)](docs/mock-mission.md)
- [Parameters and requirements](config/README.md)
- [Debug maps](maps/README.md)
- [Code documentation (Doxygen, RQ8.2)](https://shine574269.github.io/leo-rover-navigation/): generated from the docstrings in the code and updated by the doxygen.yml GitHub Actions workflow after each push to main. To build locally: `sudo apt install doxygen graphviz && doxygen Doxyfile`, then open `docs/doxygen/html/index.html`

## Course references

- [Task 8: Mapping and Navigation](https://github.com/UoMMScRobotics/UOMDocumentationForLeoRover/blob/main/Task08_Mapping_and_Navigation/MappingAndNavigation.md)
- Design Requirements Analysis Coursework v2.0: autonomously retrieve coloured objects and put them into the colour-matched storage bins at the start.

This repository covers part of the system only and is not yet a complete autonomous pick-and-place system. The licence is still to be chosen by the team (TODO in package.xml).

## Updating the code

```bash
cd ~/leo_ws/leo-rover-navigation
git pull
rm -rf build install log
colcon build --symlink-install
```
