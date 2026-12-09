# Real-robot test procedure: navigation, exploration and mission

A checklist for testing the navigation and task-scheduling software on the real Leo Rover,
in the order the tests are run in a lab session. Each test has its set-up, steps and pass
criterion; record every attempt in the [results table](#results-table).

- How to build and start the software, and what to do when something does not start:
  [testing-and-usage.md](testing-and-usage.md).
- The formal requirement-by-requirement verification (evidence for the traffic-light
  analysis): [verification.md](verification.md). The pass criteria below follow it and the
  submitted DR sheet; where a test here only prepares a requirement, it says so.

Run the tests in order: a test only makes sense once the ones before it pass. Tests T1–T9
need only the navigation packages (no perception, no arm); T10–T14 need the whole robot.

| Part | Tests | Needs |
| --- | --- | --- |
| A. Set-up | T1 sensors and TF, T2 robot outline | Lidar driver on the NUC |
| B. SLAM + Nav2 | T3 mapping, T4 single goals, T5 obstacle on the path, T6 narrow gap, T7 stuck recovery | `exploration_test.launch.py explore:=false` |
| C. Exploration | T8 half arena, T9 whole arena | `exploration_test.launch.py` |
| D. Full mission | T10 parking at a block, T11 parking at a bin, T12 full mission, T13 blocks missing, T14 repeat runs | Perception (Millicent), arm server (Mitesha), `mission.launch.py` |

## Every session

### Record at the start

| Item | Value |
| --- | --- |
| Date, place | |
| Testers (robot / keyboard / video) | |
| Git commit (`git rev-parse --short HEAD` in the team repository) | |
| Battery level | |
| Arena layout (photo) | |
| Parameters changed from the repository | |

### Safety

There is no hardware e-stop or remote control yet.

- One person stays next to the robot, ready to lift it or switch it off; one at the keyboard.
- Keep a keyboard teleop terminal open: `ros2 run teleop_twist_keyboard teleop_twist_keyboard`
  (`k` = stop). Pause exploration before driving with it.
- Keep this command typed in a terminal, ready to press Enter:
  `ros2 topic pub --once /explore/resume std_msgs/msg/Bool '{data: false}'`
- Ctrl+C in the launch terminal stops Nav2 sending velocities.
- The NUC is behind the lidar: the robot cannot see behind itself.
- If the robot is connected to the lab computer by a cable, someone handles the cable.

### Start-up (every terminal: `source ~/team-repo/install/setup.bash`)

1. On the NUC: `ros2 launch rplidar_ros rplidar_a2m12_launch.py`.
2. Same `ROS_DOMAIN_ID` on the NUC and the lab computer (`echo $ROS_DOMAIN_ID`).
3. `ros2 node list | grep slam`: if `/slam_toolbox` is already running, add `slam:=false`
   to every launch command below.
4. For a bag of each run, add `record_bag:=true` to `exploration_test.launch.py` (saved in
   `~/bags/`). Film every run on a phone.

## A. Set-up

### T1 Sensors and TF

| | |
| --- | --- |
| Set-up | Robot on the floor at the start, lidar driver running, nothing else started |
| Steps | `ros2 topic hz /scan`; `ros2 run tf2_ros tf2_echo odom base_footprint`; `ros2 run tf2_ros tf2_echo base_link laser`. Then start `exploration_test.launch.py explore:=false` and in RViz (`ros2 launch nav2_bringup rviz_launch.py`) show `/scan` and `/scan_filtered` |
| Pass | `/scan` at about 10 Hz; both transforms print; points on the robot itself (arm, NUC, mast) are in `/scan` but **not** in `/scan_filtered`; nothing outside the robot is removed |
| If not | No `odom → base_footprint`: add `ekf:=true`. No `base_link → laser`: add `publish_lidar_tf:=true`. Robot points left in `/scan_filtered`: enlarge the box in `config/laser_filter.yaml` |
| Also note | The angle range behind the robot hidden by the NUC (blind sector), from `/scan` in RViz |

### T2 Robot outline (RQ1.1.1, prepares RQ4.2.1)

| | |
| --- | --- |
| Set-up | Arm in its driving pose |
| Steps | Measure the widest and the longest point of the robot with a tape measure, including the lidar mount, NUC and cables |
| Pass | Width ≤ 448 mm (RQ1.1.1) |
| Then | Enter the measured outline in the `footprint` of `config/nav2_params.yaml` (both costmaps; currently 0.43 m long, width not yet measured) and the box in `config/laser_filter.yaml`. Photo with the tape measure |

## B. SLAM + Nav2

Start: `ros2 launch leo_task_scheduler exploration_test.launch.py explore:=false autostart:=true record_bag:=true`, and RViz.

### T3 Mapping (prepares RQ4.1)

| | |
| --- | --- |
| Set-up | Arena with its walls, no map loaded |
| Steps | Drive one slow loop round the arena with keyboard teleop, back to the start |
| Pass | The walls form one closed line in the map; no double walls; no trail of obstacles behind the robot's path; the start area lines up again when the robot comes back |
| If not | Trail behind the robot (NUC in the scan): `slam_params_file:=$(ros2 pkg prefix leo_rover_navigation)/share/leo_rover_navigation/config/slam_toolbox_params.yaml` and tell Omer. Gaps in the wall line: the walls are too low or the lidar sees through them; set `bounds` in `explore_lite.yaml` |

### T4 Single Nav2 goals (prepares RQ1.2.1 / RQ1.3.1)

| | |
| --- | --- |
| Set-up | Map from T3, open floor |
| Steps | In RViz send 5 **Nav2 Goal**s: 2 within 1 m, 3 at 2–4 m, different headings. After each stop, mark the robot centre on the floor and measure the error to the goal |
| Pass | 5/5 goals reached without contact; position error ≤ 50 mm (`xy_goal_tolerance`), heading within about 9° (`yaw_goal_tolerance` 0.15 rad) |

### T5 Obstacle on the path (RQ4.2, RQ4.2.2)

| | |
| --- | --- |
| Set-up | Goal 3 m away across open floor; a box (taller than the lidar plane, 0.26 m) ready |
| Steps | Send the goal; once the robot moves, put the box about 1 m ahead on its path. 3 attempts |
| Pass | It stops or goes round the box without touching it in at least 2 of 3 attempts (RQ4.2.2) |
| Also note | Repeat once with a low object (below 0.26 m, e.g. an empty bin): the lidar cannot see it, so expect a contact. This is a known limit, not a failure of this test |

### T6 Narrow gap (RQ4.2.1)

| | |
| --- | --- |
| Set-up | Gap of **robot width (T2) + 100 mm** between two boxes, checked with a tape measure; goal on the far side |
| Steps | Send the goal through the gap; 3 gaps (or 3 passes through different gaps) |
| Pass | 3/3 passes without touching (slow-motion video) |
| Also note | A gap as wide as the robot: expected that Nav2 does not try it and finds another route or reports failure |

### T7 Stuck recovery (RQ4.5, RQ4.5.1)

| | |
| --- | --- |
| Set-up | Goal 2 m away |
| Steps | Once the robot moves, block it front and sides with cardboard boxes, leaving room to turn or back up; time it. 4 attempts |
| Pass | It starts a recovery (turning on the spot or backing up) within 30 s in at least 3 of 4 attempts |
| Note | The robot cannot see behind itself (NUC): keep the area behind it clear |

## C. Exploration

Start: `ros2 launch leo_task_scheduler exploration_test.launch.py autostart:=true record_bag:=true`.
Nothing moves until `ros2 topic pub --once /explore/resume std_msgs/msg/Bool '{data: true}'`.
Watch `ros2 topic echo /explore_coverage/status` and, in RViz, `/explore/frontiers` and
`/explore_coverage/markers` (green = seen by the camera).

### T8 Exploration, half the arena

| | |
| --- | --- |
| Set-up | Half of the arena closed off, 1–2 obstacles, robot at the start |
| Steps | Request exploration and let it run until `explore_coverage` logs `Search exhausted` |
| Pass | No contact; every reachable part of the half is green in `/explore_coverage/markers`; frontiers it cannot reach are given up (red X) instead of being retried for ever; no manual intervention |
| Record | Time to `Search exhausted`, coverage fraction, interventions |

### T9 Exploration, whole arena (prepares RQ4.1, RQ4.1.1)

| | |
| --- | --- |
| Set-up | Whole arena with obstacles; 3 blocks on podiums, **all hidden from the start**; different layout in each of 3 runs (photo each) |
| Steps | As T8 |
| Pass | In each run: no contact; the camera coverage reaches every place a block could be (all 3 block positions green); `Search exhausted` reached |
| Record | Time to `Search exhausted` per run. The whole mission has 20 minutes (C2), and picking and placing three blocks also takes time; report the exploration time to the team |

## D. Full mission

Needs Millicent's detector publishing `/perception/detections` and Mitesha's
`/manipulate_object` arm server. Start:

```bash
ros2 launch leo_rover_navigation navigation.launch.py autostart:=true
ros2 launch leo_task_scheduler mission.launch.py
ros2 service call /task_scheduler/start std_srvs/srv/Trigger '{}'
ros2 topic echo /task_scheduler/status
```

Until the team's top-level launch exists, start them by hand as above. For bench runs set
`shutdown_on_complete: false` in the scheduler parameters, otherwise the robot shuts down after
the third block. `ros2 service call /task_scheduler/stop std_srvs/srv/Trigger '{}'` is a
software stop only.

### T10 Parking at a block (RQ1.2, RQ1.2.1)

| | |
| --- | --- |
| Set-up | One block on a podium 1–2 m ahead; in the scheduler parameters `exploration_enabled: false` |
| Steps | Start; once the robot has stopped next to the block, measure the horizontal distance from the block centre to the arm base. 10 attempts, different positions and directions |
| Pass | 10/10 within reach: ≤ 250 mm in the submitted DR sheet (the team may change this to the arm's 280 mm, Mitesha); the arm can touch the block without the wheels moving (RQ1.2) |
| Record | Each distance; how often the perception bridge logged `No parking pose` |

### T11 Parking at a bin (RQ1.3, RQ1.3.1)

| | |
| --- | --- |
| Set-up | The three bins at the start; the robot carries a block |
| Steps | Let it drive to the bin of the block's colour; once stopped, measure from the centre of the bin opening to the arm base. 10 attempts, all three colours |
| Pass | 10/10 within reach (as T10); the block is placed in the bin of the same colour in at least 4 of 5 consecutive attempts (RQ1.3) |

### T12 Full mission (RQ1.1, RQ4.1, RQ4.1.1, RQ4.3, RQ4.3.1, RQ4.4, RQ4.4.2)

| | |
| --- | --- |
| Set-up | New random layout with obstacles, 3 blocks hidden from the start, bins at the start; nobody touches the keyboard or teleop |
| Steps | Start and let it run to the end |
| Pass | It surveys the bins (`bins` in `/task_scheduler/status` lists three map positions), explores, finds all three blocks, drives block → bin of the same colour each time (NAVIGATING_TO_OBJECT → PICKING → NAVIGATING_TO_BIN → PLACING), and after the third block goes PLACING → SHUTTING_DOWN → COMPLETED with `outcome: all_delivered` and no new Nav2 goals; within 20 minutes; no contact |
| Evidence | Video, RViz screen recording (map built from nothing), `/task_scheduler/status` |

### T13 Blocks missing (RQ4.4.1)

| | |
| --- | --- |
| Set-up | Only two blocks in the arena |
| Steps | Start and let it run |
| Pass | After delivering both and exploring the whole arena: `Search exhausted`, state `RETURNING_HOME`, the robot drives back to the start, then `COMPLETED` with `outcome: search_exhausted` |

### T14 Repeat runs (RQ4.1, RQ4.2.2)

| | |
| --- | --- |
| Steps | T12 three times, a different layout each time |
| Pass | At least 2 full missions succeed (RQ4.1); no contact in at least 2 of 3 runs (RQ4.2.2) |

## Results table

One row per attempt (copy as needed). Status: 🟢 pass · 🟡 partial · 🔴 fail · ⚪ not run.

| Test | Date | Commit | Attempt | Layout / set-up | Result (measurement, time, contacts, interventions) | Evidence (video, bag) | Status |
| --- | --- | --- | --- | --- | --- | --- | --- |
| T1 | | | 1 | | blind sector ___° to ___° | | ⚪ |
| T2 | | | 1 | | width ___ mm, length ___ mm | | ⚪ |
| T3 | | | 1 | | | | ⚪ |
| T4 | | | 1–5 | | errors ___ / ___ / ___ / ___ / ___ mm | | ⚪ |
| T5 | | | 1–3 | | | | ⚪ |
| T6 | | | 1–3 | gap ___ mm | | | ⚪ |
| T7 | | | 1–4 | | recovery after ___ / ___ / ___ / ___ s | | ⚪ |
| T8 | | | 1 | | time ___ min, coverage ___ | | ⚪ |
| T9 | | | 1–3 | | time ___ / ___ / ___ min | | ⚪ |
| T10 | | | 1–10 | | distances ___ mm | | ⚪ |
| T11 | | | 1–10 | | distances ___ mm; correct bin ___ / 5 | | ⚪ |
| T12 | | | 1 | | time ___ min, outcome ___ | | ⚪ |
| T13 | | | 1 | | outcome ___ | | ⚪ |
| T14 | | | 1–3 | | successes ___ / 3, contacts ___ | | ⚪ |

When a test fails, note the symptom, the git commit and the bag name, and keep the bag: the
logs (`~/.ros/nav_log/`, `~/.ros/target_log/`) and the bag are what is needed to find the
cause.
