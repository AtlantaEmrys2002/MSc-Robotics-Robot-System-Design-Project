# Searching for blocks: explore_lite + camera coverage (RQ4.1.1)

## What is used now

Exploration uses **explore_lite** by default, from [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2). It is the most widely used frontier exploration package in ROS (the ROS 2 port of ROS 1 m-explore, BSD licence, CI builds on Humble and Jazzy). The code is copied into `src/third_party/m_explore_ros2`, so after `git pull` it builds together with our own packages.

We only wrote the **coverage gate node** `explore_coverage` in front of it (`coverage_gate.py`, `coverage_gate_node.py`). It does two things: it tells explore_lite what the camera has covered, and it relays pause and resume between the scheduler and explore_lite.

```mermaid
flowchart LR
    SLAM[/map<br/>slam_toolbox/] --> G[explore_coverage<br/>coverage gate]
    TF[TF map→base_footprint] --> G
    S[scheduler] -- /explore/resume --> G
    G -- /explore/coverage_map --> E[explore_lite]
    G -- /explore_lite/resume --> E
    E -- /explore/status --> G
    E -- NavigateToPose --> N[Nav2]
    G -. finish_input (only with repeat_search: false) .-> S
```

The old Python explorer is still available: start with `explorer:=legacy` to switch back.

## Why /map cannot be given to explore_lite directly

explore_lite keeps driving to the border between known and unknown space (a frontier) until the map has no unknown space left. But we are looking for **blocks**, and blocks are recognised by the camera:

- The RPLIDAR A2M12 measures up to 12 m, so standing near the start it already maps most of the arena;
- The camera recognises blocks only within a few metres, and only in front of the robot.

The offline tests compare both approaches in the same mock arena (camera facing forward, 80° field of view, 12 m lidar):

| Map given to explore_lite | Result |
| --- | --- |
| Plain SLAM map `/map` | Declares "exploration complete" once the lidar has scanned everything; **not all three blocks found** |
| Coverage gate map `/explore/coverage_map` | All 3 blocks delivered |

(`tests/test_explore_lite.py`; the matching tests for the legacy explorer are in `tests/test_mock_mission.py`.)

## What the coverage gate does

1. **Camera coverage map**: from the robot's pose, it ray-casts within the camera's field of view (`camera_fov_deg`) and range (`camera_range_m`), stopping at obstacles, and records the cells the camera has seen (`coverage.py`). In the map sent to explore_lite, cells that **the lidar knows are free but the camera has not seen yet** are marked unknown. explore_lite finds frontiers as usual, and so drives to places the camera has not looked at yet.
2. **Arena bounds (optional)**: the arena size and map are not known in advance, so by default `bounds` is **not set**; the boundary comes only from the **walls** around the arena scanned by the lidar and SLAM (confirmed 2026-11-11: the real arena uses walls, not nets, because the lidar cannot see nets; A3/A23: the lidar can detect obstacles). The mock and offline tests do not set bounds either. Two things to watch: the walls must be higher than the lidar's scan plane, and there must be no gaps the lidar can see through; otherwise the lidar sees the lab outside and explore_lite may try to explore it. The `bounds` parameter is kept as a fallback: when set, cells outside it are marked as obstacles.
3. **No motion before start**: explore_lite starts exploring as soon as it receives a map. So the gate sends no map until the scheduler first asks for exploration, and the robot does not move before `start`.
4. **Pause and resume are relayed only when they change**: when explore_lite pauses, it cancels **all** goals on Nav2, so the gate never repeats a pause, to avoid cancelling the scheduler's own navigation goal. After asking for a pause, the scheduler also waits `explore_pause_settle_sec` before sending its own goal.
5. **When the search is done (RQ4.4.1)**: the default is `repeat_search: false`. When explore_lite reports `exploration_complete`, the camera has seen every reachable place; the gate then calls `/task_scheduler/finish_input`, and the scheduler stops searching and returns to the start (RQ4.4.1). With `true`, the gate clears the camera coverage, resends the map and after 1.5 s lets explore_lite search again, until the 20-minute limit; the log shows "Search pass N complete; searching again". In both modes, a completion reported less than `min_pass_sec` after a (re)start (for example while the map is not ready) does not count and is retried; only 3 in a row count as a real end of the search.

## Changes to explore_lite (`LEO PATCH`)

See `src/third_party/m_explore_ros2/UPSTREAM.md` for details. The changes are small; everything else is the original code.

| Change | Reason |
| --- | --- |
| New parameter `face_frontier`: the goal heading points from the robot towards the frontier (the original always uses yaw = 0) | The camera only looks forward, so on arrival it should face the area not yet seen |
| **Fixed an upstream bug**: the first cell of a frontier was not counted in its centroid, so the centroid was pulled towards the map origin by size/(size+1). For example, for a 15-cell frontier 6 m away the centroid was off by about 0.4 m | The goal was off the frontier and sometimes landed inside a wall |
| Unit tests built only on request (`-DEXPLORE_LITE_TESTS=ON`) | Lab computers often lack the ament_lint and gtest packages, so the default build failed |

## Parameters (`src/leo_task_scheduler/config/explore_lite.yaml`)

| Node | Parameter | Default | Notes |
| --- | --- | --- | --- |
| explore_node | `costmap_topic` | `/explore/coverage_map` | Do **not** change it to `/map`, see above |
| explore_node | `potential_scale` / `gain_scale` | 3.0 / 1.0 | Cost = 3 × distance − 1 × frontier length; near and large frontiers first |
| explore_node | `min_frontier_size` | 0.3 m | Shorter frontiers are ignored. Too large and blocks in small corners are missed |
| explore_node | `progress_timeout` | 30 s | If the robot gets no closer to the goal within 30 s, the frontier is blacklisted |
| explore_node | `planner_frequency` | 0.33 Hz | Picks the best frontier again every 3 s |
| explore_node | `return_to_init` | false | Returning to the start is the scheduler's job (RQ4.4.1) |
| explore_node | `face_frontier` | true | See the changes above |
| explore_coverage | `camera_range_m` | 2.0 | **To confirm with Millicent**: distance at which blocks are reliably recognised |
| explore_coverage | `camera_fov_deg` | 80 | **To confirm**: horizontal field of view of the detection camera |
| explore_coverage | `bounds` | off | Arena box `[x_min, x_max, y_min, y_max]` (map frame, origin at the start); **set it once the arena is measured** |
| explore_coverage | `repeat_search` | false | See above (RQ4.4.1) |

## Watching it run

```bash
ros2 topic echo /explore_coverage/status   # pass number, coverage fraction, explore_lite status
ros2 topic echo /explore/status            # explore_lite's own status
```

In RViz: `/explore_coverage/markers` shows the area the camera has seen (green); `/explore/frontiers` shows the frontiers found by explore_lite (blue dots), with a numbered sphere at the centre of each: `#1 GOAL` (green) is the current goal, `#2`, `#3`… follow by priority with the cost in brackets, and a red `X` is blacklisted; these markers are cleared when exploration pauses or ends; `/explore/coverage_map` is the map sent to explore_lite.

## Testing exploration on its own on the real robot

`src/leo_task_scheduler/launch/exploration_test.launch.py` starts only SLAM + Nav2 (through `navigation.launch.py`) and explore_coverage + explore_lite. The scheduler, perception bridge and arm are not started. SLAM is slam_toolbox online async with slam_toolbox's own default parameters (`mapper_params_online_async.yaml`), exactly as in Omer's SLAM test on the real robot. SLAM therefore reads the raw `/scan`; Nav2 still uses `/scan_filtered`. To try this repo's tuned SLAM file instead, pass `slam_params_file:=<path to leo_rover_navigation/config/slam_toolbox_params.yaml>`.

```bash
# after the Leo Rover drivers and the lidar driver are running
ros2 launch leo_task_scheduler exploration_test.launch.py autostart:=true record_bag:=true
# the robot does not move until exploration is requested (no scheduler):
ros2 topic pub --once /explore/resume std_msgs/msg/Bool '{data: true}'
# pause at any time:
ros2 topic pub --once /explore/resume std_msgs/msg/Bool '{data: false}'
```

All `navigation.launch.py` arguments can be given (`autostart`, `slam`, `params_file`, `publish_lidar_tf`, `lidar_*`, `ekf`, ...). `explore:=false` gives SLAM + Nav2 only, for driving with teleop or sending goals from RViz. The bag goes to `~/bags/exploration_test_<time>`.

Suggested order, each step passed before the next:

1. **Checks**: `ros2 run tf2_tools view_frames` shows `map → odom → base_footprint → base_link → laser`; `ros2 topic hz /scan_filtered` ≈ 10 Hz; the arm in its driving pose does not show up in `/scan_filtered`.
2. **SLAM + Nav2** (`explore:=false`): short teleop drive, then single goals from RViz at reduced speed; check footprint, inflation and arrival.
3. **Exploration in half of the arena**: frontier choice, blacklisting of unreachable frontiers (`progress_timeout`), recovery when stuck.
4. **Exploration in the whole arena**, at least 3 different obstacle layouts.

For each run record: time until "Search exhausted", coverage fraction (`/explore_coverage/status`), collisions or contacts, manual interventions, and the bag. Keep someone ready with the remote control or e-stop throughout.

When "Search exhausted" is logged the robot stays where it is: returning to the start is the scheduler's job and is tested with the full mission (`mission.launch.py`).

## Verification

- **Offline**: explore_lite's goal selection is ported as-is into a Python model (`tests/explore_lite_model.py`, tests only), used to run full missions:
  - all three blocks delivered;
  - the lidar map alone misses blocks;
  - with one block walled in and unreachable, the search repeats until the time limit;
  - the centroid bug reproduced and fixed.
- **ROS 2 Jazzy**: GitHub Actions builds explore_lite and our packages in a `ros:jazzy-ros-base` container, starts the mock mission and requires the final state `COMPLETED / all_delivered` (`.github/workflows/ros-jazzy.yml`, team repository: `navigation-ros-jazzy.yml` at its root; `ci/e2e_mock_mission.py`). Both the new and the legacy explorer are run.
- **Real robot**: not tested yet.

## Limitations

- The coverage assumes a forward-facing camera at the front whose view is blocked by obstacles like the lidar plane; blocks behind low objects may be wrongly counted as "seen".
- Only free cells need to be seen. The obstacle cells a block sits on (podium) do not, so a block near a wall can be missed if the robot only ever sees it at the edge of the field of view (seen in the L-shaped mock arena).
- explore_lite's blacklist is not cleared between search passes: a frontier already shown to be unreachable is not visited again in the next pass.
- The mock Nav2 is fake (A* plus straight-line motion). On the real robot, Nav2's planning and recovery for frontier goals still have to be tested.
