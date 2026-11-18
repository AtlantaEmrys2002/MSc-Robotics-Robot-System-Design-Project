# Parameter files

The actual parameter files live in the packages and are installed by `colcon build`:

| File | Purpose |
| --- | --- |
| `src/leo_rover_navigation/config/nav2_params.yaml` | Nav2 (based on the Jazzy defaults, without AMCL and map_server) |
| `src/leo_rover_navigation/config/slam_toolbox_params.yaml` | SLAM parameters only for testing navigation on its own; Omer's configuration is the reference |
| `src/leo_rover_navigation/config/laser_filter.yaml` | Removes lidar points that hit the robot body |

## Parameters linked to requirements

| Parameter | Value | Reason |
| --- | --- | --- |
| `progress_checker` | 0.05 m / 30 s | RQ4.5.1: detect being stuck |
| `general_goal_checker.xy_goal_tolerance` | 0.08 m | RQ1.2.1 / RQ1.3.1: stop within the arm's reach |
| `footprint` | 425 × 448 mm rectangle | RQ1.1.1 (to be measured) |
| `footprint_padding` | 0.02 m | RQ4.2.1: pass a gap 100 mm wider than the robot without contact; a gap as wide as the robot counts as impassable (A21) |
| `obstacle_min_range` / `raytrace_min_range` / `min_laser_range` | 0.2 m | RPLIDAR A2M12 minimum range (C9) |
| `allow_unknown` / `track_unknown_space` | true | RQ4.1.1: plan into unexplored areas |
| `collision_monitor` | footprint prediction 1.2 s | RQ4.2.2: slow down and stop when an obstacle suddenly appears on the path |
| `vx_max` | 0.3 m/s | Leo Rover top speed is about 0.4 m/s; keeps a margin |

Every `CHANGED` comment in the parameter files explains why a value was changed, and `MEASURE` marks values that still have to be measured. When you change a parameter, update the table above and `tests/test_navigation_config.py` as well.
