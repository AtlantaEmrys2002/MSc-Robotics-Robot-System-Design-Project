# Target log: object_pose and approach_pose over time

`target_viz` records every block and bin the perception bridge reports to the scheduler, so
the two poses of each target can be checked over a run:

| Pose | Meaning | Drawn as |
| --- | --- | --- |
| `object_pose` | where the block / bin is (map frame), the "overall target" of a stage | cube (block), flat cylinder (bin) |
| `approach_pose` | where the base parks so the object is within 250 mm of the arm (RQ1.2.1 / RQ1.3.1); this is the Nav2 goal | arrow (heading = parking yaw) |

A thin line joins each approach pose to its object. Small dots show earlier object estimates
(how far the estimate drifted while the robot kept seeing it). A block and its bin share a
colour; completed blocks turn grey; the active block is larger. The white line runs from
the robot to the approach pose it is driving to now: the active block's while going to it
or picking it, and its bin's while carrying or placing it. Label size: `text_size_m`.

## Colours: red, green, blue

The team chose the block colours (agreed with the stakeholder): **red, green and blue**, so
the bins are red, green and blue too. The perception bridge names the measured colour of
every reported block and bin (`colour_names` / `colour_hues` / `colour_name_tolerance` in
`perception_bridge.yaml`; OpenCV hue red 0, green 60, blue 120; anything else is
`unknown`) and publishes it on `/perception_bridge/target_colours`. Blocks and bins are
paired by these names (see task-scheduling.md, "Bin survey and colour names"); colour
similarity is the fallback when a colour cannot be named. In RViz:

* bins appear as soon as they are confirmed, during the start-up survey, in their measured
  colour; unnamed bins are shown too (grey, `UNKNOWN bin`) and are paired by similarity;
* blocks and bins are drawn in their measured colour, with the label in the same colour:
  `RED block` / `active` above a block, `RED bin` below a bin (`text_size_m`, default
  0.22 m). The mock world's own ground-truth labels (shape, carried, delivered) are small,
  grey and below the block;
* a dashed line joins each block to the bin it will be put in (magenta and thick if the
  colour names differ);
* a summary below the bins (`summary_offset_m`) lists every pair, one line in each
  block's colour: `RED block -> RED bin  OK`, `MISMATCH` (magenta) or `bin not matched yet`;
* the table and the CSV have a `colour` column, the table ends with the same pair list, and
  a MISMATCH is also logged as a warning.

The mock world uses the same red / green / blue set by default (`block_colours: rgb` in
`mock_mission.yaml`; `random` and `fixed` are still there to check that nothing depends on
particular colours). Its red bin has hue 178 while the red block has hue 2, the two ends of
the OpenCV hue circle, as real red often is.

## Data flow

```
perception_bridge --(submit_target / register_bin, accepted)--> task_scheduler
        |
        +-- ~/targets (leo_task_interfaces/Target) ------+
        +-- ~/target_colours (std_msgs/String JSON) -----+--> target_viz --> CSV, table, markers
```

Bins are published under their physical ID (`bin_1`, `bin_2`, ...) with `shape` `Bin`.
Their `color` is the ID of the block that goes into them (the scheduler's colour key), or
empty while no block is matched yet.

## Outputs

* **CSV** `~/.ros/target_log/targets_<date>_<time>.csv`, one row per report (about every
  3 s per target) and per status change. Columns: time, event (`new`, `moved`, `same`,
  `status`), kind, ID, status, mission phase, object x/y, approach x/y/yaw, robot x/y/yaw,
  robot-to-approach distance, shift since the last report and since the first report,
  number of reports.
* **Table** in the log every `table_period_sec` (10 s) when something changed, and once
  more when the node stops:

```
Targets at t=22.0 s (phase: going_to_block)
id             kind  status    object (x, y)    approach (x, y, yaw)     dist_m shift_m    n  age_s
---------------------------------------------------------------------------------------------------
block_1        block active    ( 2.34,  1.06)   ( 2.00,  0.71,   47°)      1.12    0.03    2    6.6
bin:block_1    bin   bin       ( 0.20, -0.50)   ( 0.60, -0.50,  180°)      0.81    0.00    1    2.0
```

* **RViz**: `MarkerArray` on `/target_viz/markers` (already in `rviz/mock_mission.rviz`).
* **Gazebo Sim** (optional): `gazebo_markers:=true` sends the same markers to Gazebo's
  `/marker_array` service. Needs `sudo apt install python3-gz-transport13`. Set
  `gazebo_map_origin` in `config/target_viz.yaml` to the robot's spawn pose `[x, y, yaw]`
  in the Gazebo world, because SLAM puts the map origin where the robot started.

## Running

Mock mission (no robot, no Gazebo):

```bash
ros2 launch leo_task_scheduler mock_mission.launch.py rviz:=true
ros2 service call /task_scheduler/start std_srvs/srv/Trigger '{}'
```

Real robot or simulation:

```bash
ros2 launch leo_task_scheduler mission.launch.py                       # RViz markers + CSV
ros2 launch leo_task_scheduler mission.launch.py use_sim_time:=true gazebo_markers:=true
```

Only the node: `ros2 run leo_task_scheduler target_viz`.
