# Testing and usage guide

How to build, test and run the navigation and task-scheduling packages, from tests that need
no ROS at all up to the full mission on the real Leo Rover. Each level only needs to be
started once the previous one works.

| Level | What it checks | Needs |
| --- | --- | --- |
| [0. Offline tests](#0-offline-tests-no-ros) | Scheduler logic, parameters, parking poses, exploration model | Python 3 only |
| [1. Mock mission](#1-mock-mission-ros-2-no-robot) | Whole mission with fake SLAM, Nav2, camera and arm | ROS 2 Jazzy |
| [2. Gazebo simulation](#2-gazebo-simulation) | Whole mission with the real Nav2, SLAM and navigation stack in Gazebo | ROS 2 Jazzy + Gazebo Harmonic |
| [3. Real robot](#3-real-robot) | SLAM + Nav2, then exploration, then the full mission | Leo Rover, NUC, lidar |

Paths below are relative to this repository. In the team repository the same files are in
`navigation_and_tasks/` (for example `navigation_and_tasks/docs/testing-and-usage.md`).

## Packages

| Package | Contents |
| --- | --- |
| `leo_rover_navigation` | `navigation.launch.py`: laser filter, slam_toolbox, Nav2; parameters for the Leo Rover and the RPLIDAR A2M12 |
| `leo_task_scheduler` | Mission scheduler, exploration (explore_lite + camera coverage gate), perception bridge, loggers, mock world; launch files `mission.launch.py`, `exploration_test.launch.py`, `mock_mission.launch.py` |
| `leo_task_interfaces` | Team messages, services and the arm action |
| `leo_mission_sim` | Gazebo world, simulated camera detector, fake arm, `sim_mission.launch.py` |
| `leo_nav_tests` | Real-robot test scripts with PASS / FAIL results (`preflight`, `goal_test`, `recovery_test`, `explore_test`, `mission_test`), see [test-procedure.md](test-procedure.md) |
| `third_party/m_explore_ros2` | explore_lite (frontier exploration), with small changes |

## Building

### Team repository (lab computers)

Build from the repository root. `--base-paths navigation_and_tasks` builds only these
packages, so the build does not depend on the other folders:

```bash
git clone https://github.com/AtlantaEmrys2002/MSc-Robotics-Robot-System-Design-Project.git ~/team-repo   # once
cd ~/team-repo
git pull
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths navigation_and_tasks/src --ignore-src -r -y    # once; needs sudo
colcon build --symlink-install --base-paths navigation_and_tasks
source install/setup.bash
```

**Every new terminal** needs `source ~/team-repo/install/setup.bash` (and the same
`ROS_DOMAIN_ID` as the other computers, see below). Do not also source another workspace
that contains these packages (for example a separate clone of leo-rover-navigation): two
copies of the same package make it unclear which one runs.

Check the build:

```bash
ros2 launch leo_task_scheduler exploration_test.launch.py --show-args
```

It lists the arguments and starts nothing.

### This repository

```bash
git clone https://github.com/Shine574269/leo-rover-navigation.git ~/leo_ws/leo-rover-navigation
cd ~/leo_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths leo-rover-navigation/src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install`: Python files, launch files and YAML parameters are linked, so edits take
effect without rebuilding. New files still need one `colcon build`.

## 0. Offline tests (no ROS)

```bash
pip install pyyaml
PYTHONPATH=src/leo_task_scheduler python3 -m unittest discover -s tests -v
PYTHONPATH=src/leo_task_scheduler python3 -m leo_task_scheduler.dry_run     # print one scheduled mission
```

About 200 tests, two minutes. They run on GitHub on every push (`Scheduler logic`;
team repository: `Navigation – tests`). They also check that the navigation parameters still
match the requirements, so run them after changing a YAML file.

## 1. Mock mission (ROS 2, no robot)

Fake SLAM, Nav2, camera and arm in one node (`mock_world`), with the real scheduler,
exploration and perception bridge.

```bash
export ROS_DOMAIN_ID=77          # every terminal; never the real robot's domain
ros2 launch leo_task_scheduler mock_mission.launch.py rviz:=true
```

In a second terminal:

```bash
export ROS_DOMAIN_ID=77 && source install/setup.bash
ros2 service call /task_scheduler/start std_srvs/srv/Trigger '{}'
ros2 topic echo /task_scheduler/status
```

Arguments: `layout:=square | l_shape | irregular`, `explorer:=explore_lite | legacy`.
Passes when the status reaches `COMPLETED` with all three blocks delivered. GitHub runs it on
every push (`ROS 2 Jazzy build + mock mission`; team repository:
`Navigation – ROS 2 Jazzy mock mission`). Details: [mock-mission.md](mock-mission.md).

## 2. Gazebo simulation

```bash
export ROS_DOMAIN_ID=78          # never the real robot's domain
ros2 launch leo_mission_sim sim_mission.launch.py
```

Starts Gazebo, RViz, SLAM, Nav2 and the mission; the start button is pressed automatically.
Useful arguments: `gz_gui:=false` (headless, faster), `obstacles:=true`,
`auto_start:=false`. Install and details: [simulation.md](simulation.md).

## 3. Real robot

Test-by-test checklist with pass criteria and a results table: [test-procedure.md](test-procedure.md).

### Before every session

1. **Lidar driver on the NUC.** The lidar USB cable is on the NUC, so the driver runs there
   (log in to the NUC, then `ros2 launch rplidar_ros rplidar_a2m12_launch.py`). The other
   nodes can run on the NUC or on a lab computer connected to it.
2. **Same ROS domain everywhere.** `echo $ROS_DOMAIN_ID` must print the same value on the
   NUC and the lab computer (empty means 0). `env | grep ROS` must not show
   `ROS_LOCALHOST_ONLY=1` or `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
3. **Data arrives:**
   ```bash
   ros2 topic hz /scan                              # about 10 Hz
   ros2 run tf2_ros tf2_echo odom base_footprint    # wheel odometry (LeoOS)
   ros2 run tf2_ros tf2_echo base_link laser        # lidar position
   ```
   No `odom → base_footprint`: add `ekf:=true`. No `base_link → laser` (lidar not in the
   URDF): add `publish_lidar_tf:=true`; the lidar position defaults are the measured ones
   (`lidar_x:=0.069 lidar_z:=0.06`).
4. **Who runs SLAM.** Only one slam_toolbox may run. `ros2 node list | grep slam` shows
   `/slam_toolbox` if someone else already started it; then add `slam:=false` to the
   commands below.
5. **Stopping the robot.** There is no hardware e-stop or remote control yet. Keep one
   person next to the robot, ready to lift it or switch it off, and one at the keyboard.
   Ways to stop, fastest first:
   * keyboard teleop in its own terminal (`k` = stop):
     `ros2 run teleop_twist_keyboard teleop_twist_keyboard`
     (pause exploration first, otherwise Nav2 and the keyboard both drive);
   * pause exploration: `ros2 topic pub --once /explore/resume std_msgs/msg/Bool '{data: false}'`;
   * Ctrl+C in the launch terminal (Nav2 stops sending velocities);
   * lift the robot or switch it off.

   The NUC sits behind the lidar, so the robot cannot see behind itself: avoid reversing
   near obstacles.

### 3a. SLAM + Nav2 only

```bash
ros2 launch leo_task_scheduler exploration_test.launch.py explore:=false autostart:=true record_bag:=true
ros2 launch nav2_bringup rviz_launch.py          # second terminal, for the map and goals
```

1. In RViz show `/scan` and `/scan_filtered`: points on the robot body (arm, NUC, mast) must
   be in `/scan` only.
2. Drive a slow loop with keyboard teleop. The map must grow without double walls, and must
   not show a trail of obstacles behind the robot (that would be the NUC). If it does, use
   the tuned SLAM file, which reads `/scan_filtered`:
   `slam_params_file:=$(ros2 pkg prefix leo_rover_navigation)/share/leo_rover_navigation/config/slam_toolbox_params.yaml`
   (and tell Omer, who runs SLAM in the final demo).
3. Send **Nav2 Goal**s within 1 m in free space, then further away; check obstacle
   avoidance and how close the robot stops to the goal.

### 3b. Exploration

```bash
ros2 launch leo_task_scheduler exploration_test.launch.py autostart:=true record_bag:=true
```

Nothing moves until exploration is requested (there is no scheduler in this test). Wait
about 10 s for Nav2, then:

```bash
ros2 topic pub --once /explore/resume std_msgs/msg/Bool '{data: true}'     # start / resume
ros2 topic pub --once /explore/resume std_msgs/msg/Bool '{data: false}'    # pause
ros2 topic echo /explore_coverage/status                                   # pass, coverage fraction
```

Start in half of the arena, then the whole arena, then at least three obstacle layouts. The
search is over when `explore_coverage` logs `Search exhausted`; the robot then stays where it
is (returning to the start is the scheduler's job, tested in 3c). Parameters:
`src/leo_task_scheduler/config/explore_lite.yaml`, details in [exploration.md](exploration.md).

Record for each run: git commit (`git rev-parse --short HEAD`), time until
`Search exhausted`, coverage fraction, contacts with obstacles, manual interventions, the bag
(`~/bags/exploration_test_<time>`) and a phone video.

### 3c. Full mission

Needs the colour detector (Millicent) and the arm action server (Mitesha) running, and the
interfaces built in the same workspace. Until the team's top-level launch file is ready:

```bash
ros2 launch leo_rover_navigation navigation.launch.py autostart:=true       # add slam:=false if SLAM runs elsewhere
ros2 launch leo_task_scheduler mission.launch.py                            # scheduler, exploration, perception bridge
ros2 service call /task_scheduler/start std_srvs/srv/Trigger '{}'           # start the mission
ros2 service call /task_scheduler/stop std_srvs/srv/Trigger '{}'            # software stop (not an e-stop)
```

For bench tests set `shutdown_on_complete: false` in the scheduler parameters, otherwise the
robot is shut down after the third block. Requirement-by-requirement test steps and pass
criteria: [verification.md](verification.md).

## Watching and logs

| What | How |
| --- | --- |
| Mission state | `ros2 topic echo /task_scheduler/status` |
| Exploration | `ros2 topic echo /explore_coverage/status`, RViz `/explore/frontiers`, `/explore_coverage/markers` |
| Detected targets | `ros2 topic echo /perception/detections --once`; table and CSV in `~/.ros/target_log/` |
| Drive events | `~/.ros/nav_log/*.csv` (target and current position at every change of direction) |
| Bags | `record_bag:=true` on `exploration_test.launch.py`; topic list in [verification.md](verification.md) |

## Troubleshooting

| Symptom | Likely cause |
| --- | --- |
| `Package 'leo_task_scheduler' not found` | Workspace not built or not sourced in this terminal |
| `file 'exploration_test.launch.py' was not found` | Old code: `git pull`, then `colcon build` |
| `Package 'rplidar_ros' not found` | The lidar driver is not on this computer; it runs on the NUC |
| `ros2 topic list` has no `/scan` | Different `ROS_DOMAIN_ID`, localhost-only setting, or the lidar driver is not running |
| Nav2 TF errors (`extrapolation`, `timeout`) | Missing `base_link → laser` or `odom → base_footprint`, or clocks of the two computers differ (chrony) |
| Map has a trail of obstacles behind the robot | SLAM reads the raw `/scan`; use the tuned SLAM file (3a, step 2) |
| Robot does not move after `exploration_test` | Exploration was not requested (`/explore/resume`), or `autostart:=false` and Nav2 was not activated |
| `Cannot shutdown a ROS adapter that is not running` on Ctrl+C | Harmless ROS 2 shutdown message |

## Where the parameters are

| File | Contents |
| --- | --- |
| `src/leo_rover_navigation/config/nav2_params.yaml` | Footprint, speeds, controller, costmaps, recovery |
| `src/leo_rover_navigation/config/laser_filter.yaml` | Box that removes hits on the robot itself |
| `src/leo_rover_navigation/config/slam_toolbox_params.yaml` | Tuned SLAM file (`/scan_filtered`, A2M12 range) |
| `src/leo_task_scheduler/config/explore_lite.yaml` | Exploration and camera coverage |
| `src/leo_task_scheduler/config/perception_bridge.yaml` | Arm base position, reach, parking poses |
| `src/leo_task_scheduler/config/scheduler.example.yaml` | Mission options (time limit, retries, shutdown) |

More on each: [config/README.md](../config/README.md).
