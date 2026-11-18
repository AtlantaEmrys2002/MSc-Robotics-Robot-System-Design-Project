# Verification test procedure: RQ1 Mobility / RQ4 Navigation

The second-semester technical demonstration needs a traffic-light analysis of every requirement. This file gives, for each RQ1 and RQ4 requirement, the test method, the pass criterion and the evidence to keep. The pass criteria match the Verification Matrix of the submitted DR sheet (2026_11_09 version).

Status: 🟢 pass · 🟡 partial / conditional pass · 🔴 fail · ⚪ not tested

## General preparation

Before each test, record: date, place, Git commit (`git rev-parse --short HEAD`), changed parameters, battery level, tester.

Record data for later review and screenshots:

```bash
ros2 bag record -o rq_<number>_<date> /map /scan_filtered /tf /tf_static /cmd_vel \
  /task_scheduler/status /explore_coverage/status /explore/status /perception/detections \
  /navigate_to_pose/_action/status
```

Also **film it on a phone**, with the robot and the arena in view. Evidence for the demonstration is mainly video and tape-measure readings; rosbags are supplementary.

Run each test once in simulation ([mock-mission.md](mock-mission.md)) or the offline tests first; that only shows the logic is right and does not count as passing evidence.

## RQ1 Mobility

Pass criteria are copied from the Verification Matrix of the submitted DR sheet (2026_11_09 version).

### RQ1.1 Drive autonomously in the arena — Demonstration

- **Pass criterion**: during a full mission, the robot drives in the arena by itself without any remote-control input.
- **Steps**: put the remote control down, start with `/task_scheduler/start`, do not touch the remote at any point.
- **Evidence**: video of the full mission; screenshot of `ros2 topic info /cmd_vel -v` showing that the only publisher of `/cmd_vel` is Nav2 collision_monitor.

### RQ1.1.1 Width of the whole robot with the arm in its driving pose ≤ 448 mm — Inspection

- **Pass criterion**: the design drawings confirm a width of at most 448 mm; after assembly the measured width is ≤ 448 mm.
- **Steps**: put the arm in its driving pose and measure the widest point of the robot with a tape measure, including the lidar mount and cables.
- **Evidence**: drawing screenshot and photo with the tape measure. Also enter the measured value into the footprint in `nav2_params.yaml` and into `perception_bridge.yaml`.

### RQ1.2 Stop close enough for the arm to reach the block — Demonstration

- **Pass criterion**: 10/10 times, after the robot has driven to a block and stopped, the arm can touch the block **without the wheels moving** (picking it up is not required).
- **Steps**: run only SLAM, Nav2, the perception bridge and the scheduler (`exploration_enabled: false`); the robot starts 1–2 m away; once it has stopped, let the arm reach out and touch the block.
- **Evidence**: video.

### RQ1.2.1 Block ≤ 250 mm from the arm base after stopping — Test

- **Pass criterion**: 10/10 times ≤ 250 mm (the sheet says "approaches to a bin"; following the requirement itself, the block is measured).
- **Steps**: as RQ1.2; once stopped, measure the horizontal distance from the block centre to the arm base centre with a tape measure. Use different positions and directions, 10 times in total.
- **Evidence**: each measurement in the table, with photos; also record how often the perception bridge logged "No parking pose within 250 mm".
- **Related parameters**: `perception_bridge.yaml` (`arm_base_x_m`, `podium_radius_m`), `nav2_params.yaml` (`xy_goal_tolerance`).

### RQ1.3 Stop close enough to place into the bin of the same colour — Demonstration

- **Pass criterion**: in at least 4 of 5 consecutive attempts, the robot picks up a block and places it into the bin of the **same colour**.
- **Evidence**: video; state sequence from `/task_scheduler/status`.

### RQ1.3.1 Bin opening centre ≤ 250 mm from the arm base after stopping — Test

- **Pass criterion**: 10/10 times ≤ 250 mm, covering the bins of all three colours.
- **Steps**: the robot carries a block to the bin of the same colour; once stopped, measure the horizontal distance from the centre of the bin opening to the arm base.
- **Evidence**: as RQ1.2.1.

## RQ4 Navigation

### RQ4.1 No map given in advance — Demonstration

- **Pass criterion**: at least two successful full missions (explore, pick up a block, place it into a bin; the right bin is not required for this one) in a random arena layout with obstacles that requires exploration.
- **Steps**: rearrange the arena each time, empty the `maps/` folder, start from the start position.
- **Evidence**: RViz screen recording showing the map built from nothing; no `map:=` argument in the launch command.

### RQ4.1.1 Find all three blocks, including those not visible from the start — Demonstration

- **Pass criterion**: **all** three blocks are hidden behind obstacles and not visible from the start; the robot starts exploring and keeps searching until it finds the last block.
- **Evidence**: video; three "Reported block ..." lines in the perception bridge log; `/explore_coverage/status` showing the camera coverage growing.

### RQ4.2 No collisions with obstacles, podiums, bins or the arena boundary — Demonstration

- **Pass criterion**: during a full mission, the robot goes around obstacles not visible from the start, or clearly changes its route.
- **Evidence**: video; recording of the `collision_monitor_state` topic.

### RQ4.2.1 Pass a gap 100 mm wider than the robot without touching anything — Demonstration

- **Pass criterion**: during a full mission, pass at least 3 gaps of width "robot width + 100 mm" (the sheet says "less than or equal to"; following the requirement itself, the gaps are set to robot width + 100 mm).
- **Preparation**: measure the robot width first, then build the gaps from boxes or cardboard and check their width with a tape measure.
- **Evidence**: video filmed facing the gap, played in slow motion to check for contact. Also test a gap as wide as the robot and record how Nav2 reacts (expected: it treats it as impassable and finds another route).

### RQ4.2.2 Stop or go around obstacles on the path without touching them — Demonstration

- **Pass criterion**: in at least 2 of 3 consecutive full missions, the robot does not touch obstacles, podiums, the arena boundary (the sheet says nets; the real arena uses walls) or its own base.
- **Suggestion**: in at least one run, after the robot has started, put a box about 1 m ahead on its planned path, to show the requirement's own case of "obstacle on the path".
- **Evidence**: video; recording of the `collision_monitor_state` topic.

### RQ4.3 Go to the block first, then to the bin of the same colour — Demonstration

- **Pass criterion**: during a full mission, the robot explores, finds blocks, and travels between a block and the bin of the same colour (the right bin is not required for this one).
- **Evidence**: video; state sequence from `/task_scheduler/status` (NAVIGATING_TO_OBJECT → PICKING → NAVIGATING_TO_BIN → PLACING).

### RQ4.3.1 Record each bin's position in the map — Test

- **Pass criterion**: as RQ3.9 (the sheet says "See test for RQ3.9").
- **Additional evidence**: the `bins` field of `/task_scheduler/status` lists the map coordinates of the three bins. The bins' positions relative to the start can also be measured with a tape measure for comparison.

### RQ4.4 End the mission at the start — Demonstration

- **Pass criterion**: after a successful full mission, the robot shuts itself down.
- **Code behaviour**: when the third block is placed, the robot is next to the bins beside the start; it enters SHUTTING_DOWN and publishes on `/system/shutdown` (`shutdown_on_complete: true`).
- **Evidence**: video; state record `SHUTTING_DOWN` → `COMPLETED`.

### RQ4.4.1 Return to the start if exploration ends with blocks missing — Test

- **Pass criterion**: only two blocks are put in the arena; after exploring the whole arena, the robot returns to the start.
- **Code behaviour**: the log shows "Search exhausted", the state goes to `RETURNING_HOME` and finally `COMPLETED` with `outcome: search_exhausted`.
- **Evidence**: video; recordings of `/task_scheduler/status` and `/explore_coverage/status`.

### RQ4.4.2 Stop navigating after the third block — Test

- **Pass criterion**: in every full mission, the navigation software stops after the third block is placed into a bin.
- **Evidence**: state record `PLACING` → `SHUTTING_DOWN` → `COMPLETED` (`outcome: all_delivered`), with no new Nav2 goals afterwards (recording of `/navigate_to_pose/_action/status`).

### RQ4.5 Recover when stuck — Test

- **Pass criterion**: when the robot is deliberately blocked, it starts trying to recover in at least 3 of 4 attempts.
- **Evidence**: video.

### RQ4.5.1 Start recovering when it moves less than 5 cm in 30 s — Demonstration

- **Pass criterion**: when the robot is deliberately blocked, it starts recovering (backing up or turning on the spot) within 30 s in at least 3 of 4 attempts.
- **Steps**: give Nav2 a goal; after it starts, block the robot front and back with cardboard boxes (not completely: leave room to back up) and time it.
- **Evidence**: video with a timer; timestamps of the progress checker failure and recovery in the Nav2 log.

## Results table (copy one per test)

| RQ | Date | Git commit | Attempts | Passes | Measurements / notes | Evidence file | Status |
| --- | --- | --- | --- | --- | --- | --- | --- |
| RQ1.1 | | | 1 | | | | ⚪ |
| RQ1.1.1 | | | 1 | | width ___ mm | | ⚪ |
| RQ1.2 | | | 10 | | | | ⚪ |
| RQ1.2.1 | | | 10 | | | | ⚪ |
| RQ1.3 | | | 5 | | | | ⚪ |
| RQ1.3.1 | | | 10 | | | | ⚪ |
| RQ4.1 | | | 2 | | | | ⚪ |
| RQ4.1.1 | | | 1 | | | | ⚪ |
| RQ4.2 | | | 1 | | | | ⚪ |
| RQ4.2.1 | | | 3 gaps | | gap ___ mm | | ⚪ |
| RQ4.2.2 | | | 3 | | | | ⚪ |
| RQ4.3 | | | 1 | | | | ⚪ |
| RQ4.3.1 | | | see RQ3.9 | | | | ⚪ |
| RQ4.4 | | | 1 | | | | ⚪ |
| RQ4.4.1 | | | 1 | | | | ⚪ |
| RQ4.4.2 | | | 1 | | | | ⚪ |
| RQ4.5 | | | 4 | | | | ⚪ |
| RQ4.5.1 | | | 4 | | | | ⚪ |

## Known risks (may lead to amber or red)

- **RQ1.2 / RQ1.2.1 / RQ1.3.1 are not achievable with the arm where it is now**: the arm is mounted at the centre of the robot, the front is 0.21 m from the centre; adding the 2 cm clearance and the podium half-width (assumed 0.15 m), the block is at least about 0.38 m from the arm base, more than 250 mm and more than the myCobot's 280 mm reach. The perception bridge then logs "No parking pose within 250 mm" and does not report the block. Decide together with HW Design and the arm team: move the arm forward, or confirm the podium size.
- **Podiums may be lower than the lidar's scan plane**: the stakeholder said the podiums are about as high as the robot base. If the lidar is mounted higher, Nav2 cannot see the podiums and may hit one on the way elsewhere (RQ4.2). The parking-pose computation already avoids the target podium, but other podiums are still a risk. Measure it, and if needed add the podium positions to the costmap as virtual obstacles.
- **Arena boundary**: the real arena uses walls (the lidar cannot see nets). In the first test, check in RViz that the surrounding walls form a closed black line in the map; if the walls are too low or have gaps, the lidar sees beyond them and `bounds` must be set.
