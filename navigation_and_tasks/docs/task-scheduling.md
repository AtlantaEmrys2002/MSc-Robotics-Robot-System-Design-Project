# Team task scheduling (ROS 2 Jazzy)

## Scope and status

The scheduler runs the whole mission flow; its behaviour follows the submitted DR sheet (2026_11_09 version):

- Explore while looking for blocks → fetch → put into the bin of the same colour;
- After the third block, **stop navigating** (the robot is then next to the bins beside the start, RQ4.4 / RQ4.4.2), then shut down (RQ5.2 / RQ5.2.1);
- If the arena has been explored and not all three blocks were found: **stop searching and return to the start** (RQ4.4.1);
- If a grasp fails, **retry up to 3 times**; if it still fails, give up this block and keep searching (RQ2.4.1). If a block is dropped while carrying, search for it again and pick it up again (RQ2.4);
- Whatever it is doing, it stops when the **20 minutes (C2)** are up.

Optional switches: `return_home_when_done: true` makes the robot drive back to the start after the last block. `when_search_exhausted` decides what happens when exploration finishes with blocks missing: `return_home` (default, return to the start, RQ4.4.1), `stop` (stop where it is), `keep_searching` (with the exploration's `repeat_search: true`, search until the time limit).

One object is carried at a time; targets are handled in FIFO order. It does not assume vision or the arm are implemented; local verification covers pure-Python tests and simulated callbacks, not ROS 2 builds, Gazebo, Nav2 or arm integration.

| Package | Role |
| --- | --- |
| leo_task_interfaces | Target message, target submission service, bin registration service, pick/place action |
| leo_task_scheduler | Scheduler state machine, Nav2 action client, arm action client, exploration switch |

## State flow

```mermaid
flowchart TD
    A[IDLE] -->|start| SB[SURVEYING_BINS<br/>turn 45° at a time at the start<br/>until the 3 bins are registered]
    SB -->|3 bins, or one full turn| S[SEARCHING<br/>exploring]
    S -->|target received| N1[NAVIGATING_TO_OBJECT]
    N1 --> P[PICKING]
    P -->|bin registered| N2[NAVIGATING_TO_BIN]
    P -->|bin not registered| BA[NAVIGATING_TO_BIN_AREA<br/>back to the start area]
    BA --> W[WAITING_FOR_BIN<br/>turn 45° at a time to find the bin]
    W -->|vision registers the bin| N2
    N2 --> CB[CHECKING_BIN<br/>newest bin position]
    CB --> PL[PLACING]
    CB -->|bin elsewhere| N2
    PL -->|not all placed yet| S
    PL -->|expected_targets placed| SD[SHUTTING_DOWN<br/>stop navigation and shut down]
    SD --> C[COMPLETED<br/>all_delivered]
    S -->|explored, blocks missing| RH[RETURNING_HOME<br/>back to the start]
    RH --> C2[COMPLETED<br/>search_exhausted]
    P -->|grasp failed, gripper confirmed empty<br/>retry up to 3 times| P
    P -->|failed 3 times: give up this block| S
    PL -->|block dropped| S
    S -.->|20 minutes up (any state)| T[COMPLETED<br/>time_limit]
    N1 & N2 & BA -->|retries used up| E[ERROR]
    P & PL -->|carrying state unknown| E
    W -->|wait timed out| E
```

### Bin survey and colour names

The bins are next to the start (A6, C4) and the team chose the colours (red, green, blue),
so the mission begins by looking for the bins, as in the CONOPS ("Locate Starting Area and
Storage Bins"): `SURVEYING_BINS` turns on the spot at the start in 45° steps, staying
`look_dwell_sec` at each heading, until `expected_bins` (3) bins are registered, or after one
full turn. Then it searches. A bin still missing is looked for later as before
(`NAVIGATING_TO_BIN_AREA` / `WAITING_FOR_BIN`), only if a block of that colour is picked.
`survey_bins_at_start: false` restores the old start (search at once).

The perception bridge registers each bin under its colour name as soon as it is confirmed and
submits each block under its colour name, so a red block goes to the bin registered as
`red`, straight after it is picked (RQ4.3, RQ4.3.1). Fallback, colour similarity
(`tracking.update_aliases`), when a colour cannot be named (hue more than
`colour_name_tolerance` from red / green / blue, or no hue) or when the name disagrees with
the similarity match (for example two blocks that both look red): the block is submitted
under its track ID and its most similar bin under the same key. Logic: `colour_keys.py`.

Checked offline (`tests/test_explore_lite.py`): in all three mock arenas the three bins are
registered during the survey and no block needs the bin search; 30 random-colour worlds
are all delivered. Known gap, not caused by the survey: explore_lite blacklists a frontier
whose centroid is unreachable (e.g. at the end of a wall) and never clears the blacklist,
so the room behind it can be left unsearched (`test_known_gap_frontier_behind_a_wall_end`).

| Requirement | Scheduler behaviour |
| --- | --- |
| RQ4.1.1 Search until all three blocks are found | Resumes the explorer in SEARCHING; on a new target, pauses exploration first, then navigates |
| RQ4.3 Fetch the block first, then go to the bin of the same colour | NAVIGATING_TO_OBJECT → PICKING → NAVIGATING_TO_BIN → PLACING |
| RQ4.3.1 Remember bin positions | `~/register_bin` stores the bin centre and parking pose; if not registered, drive back to the start area and turn 45° at a time to find the bin |
| RQ4.4 / RQ4.4.2 Stop navigating after the third block | PLACING → SHUTTING_DOWN → COMPLETED (`all_delivered`); stops next to the bins beside the start |
| RQ5.2 / RQ5.2.1 Shut down when finished | SHUTTING_DOWN publishes on `/system/shutdown` (`shutdown_on_complete: true`) |
| RQ4.4.1 Return to the start if exploration ends with blocks missing | Explorer reports "no unexplored area" → stop searching → RETURNING_HOME → COMPLETED (`search_exhausted`); queued or carried blocks are delivered first |
| RQ2.4 / RQ2.4.1 Retry failed grasps | Arm reports failure and gripper confirmed empty: send pick again, up to `max_pick_retries` (3) times; if it still fails, give up this block (`given_up`) and keep searching. Block dropped while placing (failure and gripper empty): back to SEARCHING, pick it up again after vision reports it again. Place failed but still holding: retry up to 3 times |
| RQ2.1.2 The arm receives F_R coordinates | Block and bin positions sent to the arm are converted to `base_link` (`manipulator_input_frame`) |
| RQ5.4 / RQ8.1 Show the current state | Every state change is logged as "State: A -> B"; the `~/status` topic is published continuously |
| C2 20-minute limit | Timer starts at start (`mission_time_limit_sec: 1200`); when it runs out, any state stops: Nav2/arm goals are cancelled, exploration paused, `outcome: time_limit` |

A stop can be requested at any stage and leads to a latched STOPPED. There is no automatic restart, no skipping of grasp confirmation and no endless retrying. Navigation failures are retried at most `max_nav_retries` extra times; pick and place retry a limited number of times as in the table; server timeouts, communication errors, action timeouts, and the arm reporting "not sure whether holding" go straight to ERROR. Entering STOPPED/ERROR pauses the explorer.

If the time limit is reached while the arm is picking or placing, the carrying state is recorded as unknown (`holding_object: null`) and must be checked by a person.

### Bins the lidar cannot see

Measured on 2 Dec 2026: the bins are 0.206 m wide and 0.205 m tall with a 0.151 m opening,
and the lidar scan plane is about 0.23 m above the floor (0.258 m before the lidar was lowered on 9 Dec). The lidar looks over the bins, so they
are never in the SLAM map and only the camera knows where they are:

* **Nav2 avoids them through obstacle points.** `perception_bridge` publishes a small disc of
  points for every confirmed bin and block (podium) on `~/virtual_obstacles`
  (`sensor_msgs/PointCloud2`, map frame), and both Nav2 costmaps mark them (obstacle layer
  source `virtual` in `nav2_params.yaml`). The disc (`bin_obstacle_radius_m`, 5 cm) is
  smaller than the bin so that the parking pose next to it stays free in the 5 cm costmap;
  the inflation layer keeps paths away. An object that has not been seen yet is not avoided.
* **Parking poses avoid the other bins and podiums** (`plan_approach(..., avoid=...)`), which
  the map check alone would not notice.
* **The newest bin position is used for the drop.** A bin's position follows its last few
  detections (`bin_memory_hits`), usually the closest look, and is registered again when it
  changes by 2 cm. While the robot drives to a bin the scheduler keeps the goal; on arrival
  (`CHECKING_BIN`, `bin_check_sec`) it takes the newest position and sends it to the arm
  with the place goal. If the bin is more than `bin_recheck_move_m` (4 cm) from where the
  parking pose was planned for, the robot parks again first (once).

The opening leaves about 5 cm either side of a 5 cm block, which is about the navigation
tolerance: the arm should still centre on the opening with its own camera before releasing
(Mitesha). CHECK that the camera sees the bin when the robot is parked next to it.

## Colours: chosen as red, green and blue, but the code does not depend on specific colours

The team has chosen red, green and blue blocks (bins in the same colours), but the code does not hard-code these three colours and works with other colours too. Vision reports HSV values; the perception bridge groups them by hue and produces colour labels such as `hue_014` (see [perception-bridge.md](perception-bridge.md)). The scheduler accepts any colour label and delivers a block to the bin with the **same label** (case-insensitive, surrounding spaces ignored). In practice the perception bridge fills each block's colour field with the block's own ID, picks a bin for it by colour similarity and registers that bin under the same ID, so lighting shifts, or two colours ending up in the same group, do not matter (see [perception-bridge.md](perception-bridge.md)). Set the `colors` parameter only to restrict the accepted labels.

## Blocks that waited too long in the queue

While a block is being delivered, vision may already have seen and submitted the next one. When its turn comes and its detection is older than `target_max_age_sec`, the scheduler **drops this target and keeps searching** instead of stopping with an error. Vision simply submits it again with the same ID the next time it sees it. So vision should keep reporting blocks while it sees them; duplicate submissions are rejected and do no harm.

## Try the logic without ROS or Gazebo

```bash
PYTHONPATH=src/leo_task_scheduler python3 -m leo_task_scheduler.dry_run              # full mission
PYTHONPATH=src/leo_task_scheduler python3 -m leo_task_scheduler.dry_run --missing    # only two blocks found
PYTHONPATH=src/leo_task_scheduler python3 -m leo_task_scheduler.dry_run --fail pick  # grasp fails
PYTHONPATH=src/leo_task_scheduler python3 -m unittest discover -s tests -v
```

The demo simulates exploring, finding blocks, registering bins on the way, delivering and stopping. `--missing` simulates finding only two blocks and searching until the time limit. It only simulates action results, not motion, sensors, grasping or obstacle avoidance.

## Team interfaces

### Vision (Millicent) → perception bridge → scheduler

The vision module only has to publish detections (`/perception/detections`, `DetectionArray`). Coordinate transforms, merging into stable IDs, computing parking poses and calling the two services below are done by `perception_bridge`, see [perception-bridge.md](perception-bridge.md).

The scheduler's two services (they can also be called by hand for testing):

- `/task_scheduler/submit_target` (`SubmitTarget`): `object_id`, `color`, `object_pose`, `approach_pose`;
- `/task_scheduler/register_bin` (`RegisterBin`): `color`, `bin_pose` (centre of the bin opening), `approach_pose`.

All poses are `geometry_msgs/PoseStamped` with frame_id `map` and the real detection timestamp; only planar poses are accepted (z = 0, yaw only). `approach_pose` is the base parking pose, not the object position. A bin may be registered again to refresh its position, but while the robot is driving to or placing into a bin, new positions for that bin are not accepted. If the bin of a picked block's colour is not registered yet, the robot drives back to the start area and turns 45° at a time, pausing `look_dwell_sec` (default 2 s) in each direction so vision has time to confirm the bin; if none is found within `bin_wait_timeout_sec`, it goes to ERROR.

### Exploration (explore_lite + `explore_coverage`, see [exploration.md](exploration.md))

- The scheduler publishes `true` on `/explore/resume` (`std_msgs/Bool`) to resume exploration and `false` to pause it. The coverage gate relays it to explore_lite (`/explore_lite/resume`), only when it changes. After pausing, the scheduler waits `explore_pause_settle_sec` (default 1 s) before sending its own Nav2 goal, because explore_lite cancels all Nav2 goals when it pauses.
- Default (`repeat_search: false`, RQ4.4.1): when explore_lite reports no frontiers left, the gate calls `/task_scheduler/finish_input` (`std_srvs/Trigger`), and the scheduler stops searching and returns to the start (`when_search_exhausted: return_home`).
- With `repeat_search: true`, the gate starts the next search pass itself without telling the scheduler (used with `when_search_exhausted: keep_searching`, searching until the time limit).
- The legacy Python explorer (`explorer:=legacy`) uses the same interface.

### Navigation (Nav2)

Uses the standard `nav2_msgs/action/NavigateToPose`, default `/navigate_to_pose`. The scheduler sends the base position and heading in map coordinates each time; paths, control, recovery and obstacle avoidance are Nav2's job. The start is the SLAM map origin, `home_pose: [0, 0, 0]`. The scheduler does not start Nav2 and does not publish cmd_vel directly.

### Arm (Mitesha)

The arm side implements the server of `leo_task_interfaces/action/ManipulateObject`, default `/manipulate_object`.

| Field | Meaning |
| --- | --- |
| operation | `pick` or `place` |
| target | Current object ID, colour group, **shape** (Pyramid / Cuboid / Cube / Sphere, from vision), planar reference position, parking pose for the grasp |
| bin_approach_pose | Base parking pose for the matching bin, **not the arm's release pose** |
| bin_pose | **New**: centre of the bin opening (from RegisterBin). For `pick`, if the bin is not registered yet, both poses are empty (frame_id "") |
| result.success | Whether the pick or place succeeded |
| result.holding_known | Whether the carrying state has been reliably confirmed |
| result.holding_object | If holding_known=true, whether an object is still held |
| result.message | Result or reason for failure |

The mission can only continue if the action state is SUCCEEDED and success=true; after pick, holding_known=true and holding_object=true must be confirmed; after place, holding_known=true and holding_object=false. The arm side is responsible for close-range re-detection, 3D grasp and place poses, reachability, trajectories and verifying the carrying state; it supports action cancellation and returns to a pose suitable for driving before reporting success.

### Frames (RQ2.1.2)

`target.object_pose` and `bin_pose` sent to the arm are converted with TF into the robot frame F_R (`base_link`, base centre, A11) at the time of sending; the arm side then converts them to F_M. The parking poses (`approach_pose`, `bin_approach_pose`) stay in `map` coordinates. If the arm needs another frame, change `manipulator_input_frame`; set it to an empty string to send `map` coordinates.

### Shutdown (RQ5.2 / RQ5.2.1)

After the last block the scheduler enters SHUTTING_DOWN and publishes on `/system/shutdown` (LeoOS, `std_msgs/Empty`) to shut the Leo Rover down. The real-robot config `scheduler.example.yaml` has `shutdown_on_complete: true`; for bench debugging set it to false so it only stops and logs.

## Building and starting on Jazzy

On the real robot, one command starts the scheduler, exploration (explore_lite + coverage gate) and the perception bridge (start the drivers, lidar, SLAM and Nav2 first):

```bash
ros2 launch leo_task_scheduler mission.launch.py
```

Without a robot, run the full mission in the mock world, see [mock-mission.md](mock-mission.md).

Starting the scheduler on its own:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 run leo_task_scheduler scheduler --ros-args \
  --params-file /absolute/path/to/scheduler.yaml
```

(In the team repository: from its root, with `colcon build --symlink-install --base-paths navigation_and_tasks`.)

Parameters are in the package's `config/scheduler.example.yaml`; `expected_targets` is 3 (C10) and no colours need configuring. In simulation add `-p use_sim_time:=true`.

After start-up the node waits in IDLE and does not move by itself:

```bash
ros2 service call /task_scheduler/start std_srvs/srv/Trigger '{}'
ros2 topic echo /task_scheduler/status
ros2 service call /task_scheduler/finish_input std_srvs/srv/Trigger '{}'   # simulate "search finished"
ros2 service call /task_scheduler/stop std_srvs/srv/Trigger '{}'
```

stop is only a software cancellation request: the service returning does not mean the robot has stopped, so check that the base and arm have actually stopped. It is not a hardware emergency stop. ERROR/STOPPED do not accept a new start; the state is kept in memory only, so before restarting check by hand which objects have been delivered.

## Interface changes

- `ManipulateObject.action` has a new `bin_pose` field; the arm side must rebuild the interfaces.
- New `RegisterBin.srv`.
- State `WAITING_FOR_TARGETS` renamed to `SEARCHING`.
- Colours no longer need configuring; the `colors` parameter is unset by default.
- `Target.msg` has a new `shape` field (shape reported by vision), available to the arm for grasping.
- The detection interface now uses Millicent's format (HSV colour + shape type), see [perception-bridge.md](perception-bridge.md).
