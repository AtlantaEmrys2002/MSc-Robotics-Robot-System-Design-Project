# Mock mission: run the whole flow without a robot

The mock world `mock_world` replaces the real modules with a fake SLAM map, TF, Nav2, arm and camera detections; **the scheduler, the exploration (explore_lite + coverage gate) and the perception bridge are the real code**. It lets us check the interfaces and the whole mission flow before the teammates' modules are finished.

**Simulation only.** The mock node provides fake `/navigate_to_pose` and `/manipulate_object` servers, so never run it in the same ROS domain as the real Leo Rover.

## Without ROS: offline end-to-end tests

```bash
pip install pyyaml
PYTHONPATH=src/leo_task_scheduler python3 -m unittest tests.test_mock_mission -v
PYTHONPATH=src/leo_task_scheduler:tests python3 -m unittest tests.test_explore_lite -v   # explore_lite version
```

The tests run a full mission: explore an unknown arena → find the blocks (random colours, to check that the code does not depend on specific colours) → report them after tracking and parking-pose planning → register the bins → deliver the blocks one by one → stop after the third block (RQ4.4.2). Blocks already in a bin and the block held by the arm stay visible, to check that they are not reported again. Further cases: when one block is walled in and unreachable, the robot returns to the start after exploring (RQ4.4.1, `test_explore_lite.py`); the optional "search until the time limit" mode; lidar-only exploration misses blocks.

## Running on ROS 2 Jazzy

```bash
export ROS_DOMAIN_ID=77          # set in every terminal, keeps away from the real robot
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
ros2 launch leo_task_scheduler mock_mission.launch.py rviz:=true
```

(In the team repository: from `ws_main`, with `colcon build --symlink-install --base-paths src/navigation_and_tasks`.)

`rviz:=true` also opens RViz (leave it out if you don't need to watch). `layout:=l_shape` or `layout:=irregular` switches to an L-shaped or irregular arena (slanted walls, a notch); the default is `square`. The robot never knows the arena shape in advance. Exploration uses explore_lite by default; add `explorer:=legacy` to switch back to the old Python explorer for comparison.

In another terminal:

```bash
export ROS_DOMAIN_ID=77 && source install/setup.bash
ros2 service call /task_scheduler/start std_srvs/srv/Trigger '{}'
ros2 topic echo /task_scheduler/status         # scheduler status
ros2 topic echo /explore_coverage/status       # exploration status (pass number, coverage fraction)
```

## What you see in RViz

| On screen | Meaning |
| --- | --- |
| Grey / white / black map | Area the lidar has scanned so far (white = free, black = wall or obstacle, grey = not scanned yet), equivalent to the SLAM map |
| **Translucent green cells** | **Area the camera has already looked at.** The explorer's goal is to turn all reachable free space green |
| Blue dots | Frontiers found by explore_lite: the border between ground the camera **has and has not** seen (not the edge of the lidar map, so they can appear in the middle of mapped free space) |
| Small spheres + numbers | Centre of each frontier. `#1 GOAL` (green) is the robot's current goal, `#2`, `#3`… (grey) follow by priority, with the cost in brackets (lower is preferred); a red `X` is blacklisted |
| Cyan rectangle | Robot outline (425 × 448 mm) |
| Yellow triangle | Camera field of view (2.5 m, 80°) |
| Small coloured cubes / spheres / cylinders with text above | Blocks (coloured by their HSV); the text is the shape, then carried when picked and delivered when in a bin |
| Large translucent boxes | Bins |
| Axes `map`, `base_footprint` | Map origin (the start) and the robot's current pose |

Roughly what happens: the robot first turns on the spot and explores outwards; the map (white) grows quickly, while the green area spreads more slowly behind the camera. When a block is seen, explore_lite pauses, the robot drives over and picks it up, drives back to the start to find the bin, places it, and continues exploring.

The mock Nav2 first plans an A* path on the true map that **goes around walls and podiums** (with a 0.2 m robot-radius margin), then drives along that polyline, so it no longer "drives through walls". It uses the mock arena's true map, not the SLAM map, and its paths are rougher than real Nav2; it is only for watching the flow.

Expected result: the scheduler ends in `COMPLETED` with `outcome` `all_delivered`, and `completed` holds three IDs (the code does not depend on specific colours, so they are hue labels like `hue_029_1`). After the last block the robot **stops where it is** and does not drive back to the start; the log shows "the real robot would shut down now" (in the mock, `shutdown_on_complete: true` only logs).

## Goal and current pose at each turn (for the hardware team)

The `nav_logger` node prints the pose in terminal A every time the direction changes; it runs in both the mock and the real mission (`mission.launch.py`):

```
[nav_logger]: GOAL current (0.00, 0.00, 0 deg) -> target (2.40, 1.10, 25 deg) dist 2.64 m bearing +25 deg
[nav_logger]: TURN current (0.00, 0.00, 31 deg) -> target (2.40, 1.10, 25 deg) dist 2.64 m bearing -6 deg turned +31 deg
[nav_logger]: STOP current (2.40, 1.10, 25 deg) -> target (2.40, 1.10, 25 deg) dist 0.00 m bearing +0 deg
```

- **GOAL**: a new navigation goal was received;
- **TURN**: the heading changed by more than `turn_threshold_deg` (default 30°) since the previous line, including turning on the spot;
- **STOP**: the robot stopped and stayed still for more than 1 s;
- **STATE**: the mission phase changed, e.g. from exploring to going_to_block;
- The `[...]` at the end of each line is the **mission phase**, followed by whether a block is carried (`carrying`) and the ID of the block being handled. Phases: `idle`, `exploring`, `going_to_block` (driving to a detected block), `picking`, `carrying_to_bin`, `carrying_to_start_area` (carrying a block back to the start area to look for its bin), `looking_for_bin` (turning on the spot to find a bin), `placing`, `returning_home`, `finished`, `stopped` / `error`;
- `current` is the robot's position (x, y) and heading, `target` the navigation goal's position and heading, both in map coordinates (metres, origin at the start); `dist` is the straight-line distance to the goal; `bearing` is the goal direction relative to the robot's heading (positive = left, negative = right); `turned` is how far it turned this time.

The same data is written to `~/.ros/nav_log/nav_<date>_<time>.csv` (one file per start), which opens directly in Excel. Columns: `time_s`, `event`, `status` (mission phase), `carrying` (yes / no), `block` (block ID), current x / y / heading, target x / y / heading, `distance_m`, `bearing_to_target_deg`, `turned_deg`. Parameters are in `config/nav_logger.yaml`: how many degrees count as a turn (`turn_threshold_deg`) and where the CSV goes (`csv_dir`; `""` writes no file).

The target is the last point of Nav2's global path `/plan`, so goals from both the scheduler and explore_lite are logged. The mock world also publishes `/plan`.

## The mock world (`mock_world_model.py`)

- 8 × 8 m arena with walls all around (visible to the lidar, like the real arena); the start is at the map origin facing +x. The explorer does **not** know the arena size (no `bounds`); the boundary comes only from the nets the lidar has scanned. A few walls inside hide some blocks from the start (A19, C3);
- Three blocks on podiums and three bins near the start, not in a straight line (C4);
- **Block colours**: by default the mock uses the colours the team chose, red, green and blue (`block_colours: rgb`); each bin has the same colour as its block but is matte, and the red bin's hue is on the other side of the hue wrap (178 vs 2). The code does not depend on specific colours, so `block_colours: random` picks three random colours at each start instead, with hues at least 40° apart; in about one run in four, one block is white or black. Terminal A prints the colours at the start, e.g. `MOCK colours (seed 4187; ...)`. To repeat a random run, set `colour_seed` to the printed number; for the fixed orange, purple and yellow set, set `block_colours: fixed`;
- **No map loaded in advance**: the mock world knows the whole arena (it has to, to simulate it), but `/map` only contains what the lidar has scanned so far plus a ring of unknown cells, and it keeps growing during exploration, like slam_toolbox. The robot learns the arena's size, shape and boundary only from this growing map;
- Lidar: 12 m ray casting; camera: 2.5 m, 80° forward, with occlusion, publishing detections at 5 Hz on `/perception/detections` (robot frame);
- Fake Nav2: if the goal is in free space and reachable, it plans an A* path around walls and drives along the polyline (0.5 m/s); if the goal is inside an obstacle or walled in, it fails. A new goal pre-empts the current one, as in Nav2;
- Fake arm: finds the nearest block, or bin of the same colour, and succeeds only within 0.6 m (the real arm also re-detects when close, so it does not depend on the scheduler's IDs).

## Not simulated

Motion and collisions along the path, sensor noise, SLAM drift and loop closure, real recognition errors. The mock shows that the **flow and interfaces** are right; it does not show that obstacle avoidance, localisation or grasping work on the real robot.

Origin: ported from `mock_world.py` in PR #1. The original used `asyncio.sleep` inside rclpy action callbacks, which the rclpy executor does not support; it now uses a multi-threaded executor and plain waits. The original drove a separate state machine through a JSON topic; it now publishes the team's `DetectionArray` interface, which the real perception bridge processes.
