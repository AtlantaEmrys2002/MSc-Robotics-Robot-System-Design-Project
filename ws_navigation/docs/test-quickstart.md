# Navigation test quick start

The short version of how to test the navigation part: SLAM, SLAM + navigation,
SLAM + navigation + exploration, the Gazebo simulation and the whole robot. In the team
repository everything below is in `navigation_and_tasks/`.

- Full checklist with set-up, pass criteria and a results table: [test-procedure.md](test-procedure.md)
- Build and usage guide: [testing-and-usage.md](testing-and-usage.md)

## Build

From the team repository root, after each `git pull`:

```bash
cd ~/team-repo && git pull
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --base-paths navigation_and_tasks
source install/setup.bash          # in every new terminal
```

## Before each real-robot session

1. Start the lidar driver on the NUC: `ros2 launch rplidar_ros rplidar_a2m12_launch.py`
2. Run `ros2 run leo_nav_tests preflight`. It checks `ROS_DOMAIN_ID`, the `/scan` rate, the
   clock offset between the two computers, the TF (`odom → base_footprint`,
   `base_footprint → laser`) and the number of SLAM nodes. It moves nothing.
   - TF `odom` missing: add `ekf:=true` to the launch commands below.
   - TF `laser` missing: add `publish_lidar_tf:=true`.
   - `/slam_toolbox` already running: add `slam:=false`.
3. There is no e-stop yet. Keep one person at the robot, and keep keyboard teleop open:
   `ros2 run teleop_twist_keyboard teleop_twist_keyboard` (`k` = stop).

## Test scripts (`leo_nav_tests`)

| Script | Test |
| --- | --- |
| `ros2 run leo_nav_tests preflight` | Ready to test? (`--navigation` also checks SLAM + Nav2) |
| `ros2 run leo_nav_tests goal_test` | Nav2 goal accuracy |
| `ros2 run leo_nav_tests recovery_test` | Recovery when stuck |
| `ros2 run leo_nav_tests explore_test` | Exploration time, coverage, distance |
| `ros2 run leo_nav_tests mission_test` | Whole mission, judged |

Each one prints PASS / FAIL and saves JSON / CSV with the git commit to
`~/nav_test_results/`. They ask before the robot moves, Ctrl+C stops them, and `--help`
lists the options.

## 1. SLAM only

```bash
ros2 launch slam_toolbox online_async_launch.py      # default parameters, as Omer tested
ros2 launch nav2_bringup rviz_launch.py
```

Drive a slow loop with teleop.

- **Pass:** the walls form one closed line, with no double walls and no trail of obstacles
  behind the robot.
- **Trail behind the robot** (the NUC is behind the lidar): use our SLAM configuration,
  which reads the filtered scan: `ros2 launch leo_rover_navigation navigation.launch.py`.

## 2. SLAM + navigation

```bash
ros2 launch leo_task_scheduler exploration_test.launch.py explore:=false autostart:=true record_bag:=true
ros2 launch nav2_bringup rviz_launch.py
ros2 run leo_nav_tests preflight --navigation     # SLAM + Nav2 up?
ros2 run leo_nav_tests goal_test                  # goal accuracy (goals within 1 m, ends at the start)
ros2 run leo_nav_tests recovery_test              # block the robot once it moves; run 4 times
```

- **Pass:** goals reached within 5 cm / 9°; recovery starts within 30 s in at least 3 of 4
  runs.
- **Also check by eye:** a box put on the path is avoided, and a gap of robot width + 100 mm
  is passed without contact.

## 3. SLAM + navigation + exploration

```bash
ros2 launch leo_task_scheduler exploration_test.launch.py autostart:=true record_bag:=true
ros2 run leo_nav_tests explore_test --layout "half arena"     # starts exploration, records until done
```

- **Order:** half the arena first, then the whole arena with the blocks hidden from the start,
  in 3 different layouts.
- **Pass:** the search finishes (`Search exhausted`), every place a block could be is green in
  RViz (`/explore_coverage/markers`), and there are no contacts. Count contacts yourself
  (`--contacts N`).
- The robot stays where it finishes; returning home is the scheduler's job.
- To pause by hand: `ros2 topic pub --once /explore/resume std_msgs/msg/Bool '{data: false}'`

## 4. Gazebo simulation

```bash
export ROS_DOMAIN_ID=78                                  # never the real robot's domain
ros2 launch leo_mission_sim sim_mission.launch.py        # obstacles:=true for narrow gaps, gz_gui:=false for no Gazebo window
```

The mission starts by itself. What to watch:

- **RViz:** the map growing, green camera coverage, frontiers, and each block found shown as a
  cube with an arrow for its parking pose.
- **Terminal:** `State: A -> B`, `Registered the red bin ...`, `fake arm: place ... -> placed`.
- **Status:** `ros2 topic echo /task_scheduler/status`.
- **Pass:** `SIM: shutdown received ... delivered 3 of 3`.

Details: [simulation.md](simulation.md).

## 5. Whole robot (full mission)

This needs Millicent's detector (`/perception/detections`) and Mitesha's arm server
(`/manipulate_object`). For bench runs, set `shutdown_on_complete: false` in
`scheduler.example.yaml`.

```bash
ros2 launch leo_rover_navigation navigation.launch.py autostart:=true    # + slam:=false if SLAM runs elsewhere
ros2 launch leo_task_scheduler mission.launch.py
ros2 run leo_nav_tests mission_test --layout "..."                       # presses start, records, judges
ros2 run leo_nav_tests mission_test --expect search_exhausted            # only 2 blocks in the arena
```

- **Pass:** COMPLETED with `all_delivered`, 3 blocks delivered, 3 bins recorded in the map,
  within 20 min, shutdown requested, no Nav2 goals after the end, no contacts.
- Ctrl+C sends `/task_scheduler/stop`. That is a software stop, not an e-stop.

## Note for the team repository

The `.github/workflows/navigation-*.yml` files in the team repository are installed by
`tools/sync_to_team_repo.sh`. Do not edit them there; they are replaced at the next sync.
Edit `tools/team_workflows/` in Shine574269/leo-rover-navigation instead.
