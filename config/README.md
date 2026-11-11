# 参数文件

实际参数文件放在功能包里，随 `colcon build` 一起安装：

| 文件 | 用途 |
| --- | --- |
| `src/leo_rover_navigation/config/nav2_params.yaml` | Nav2（基于 Jazzy 默认文件，没有 AMCL 和 map_server） |
| `src/leo_rover_navigation/config/slam_toolbox_params.yaml` | 仅用于导航单独测试的 SLAM 参数；正式配置以 Omer 的为准 |
| `src/leo_rover_navigation/config/laser_filter.yaml` | 去掉雷达扫到的车身点 |

## 与需求对应的参数

| 参数 | 值 | 依据 |
| --- | --- | --- |
| `progress_checker` | 0.05 m / 30 s | RQ4.5.1：判定卡住 |
| `general_goal_checker.xy_goal_tolerance` | 0.08 m | RQ1.2.1 / RQ1.3.1：停在机械臂可达范围内 |
| `footprint` | 425 × 448 mm 矩形 | RQ1.1.1（待实测） |
| `footprint_padding` | 0.02 m | RQ4.2.1：比车宽 100 mm 的间隙可无接触通过；与车同宽的间隙视为不可通过（A21） |
| `obstacle_min_range` / `raytrace_min_range` / `min_laser_range` | 0.2 m | RPLIDAR A2M12 最小测距（C9） |
| `allow_unknown` / `track_unknown_space` | true | RQ4.1.1：可以往未探索区域规划 |
| `collision_monitor` | footprint 预测 1.2 s | RQ4.2.2：路径上突然出现障碍时减速、停车 |
| `vx_max` | 0.3 m/s | Leo Rover 最高约 0.4 m/s，留余量 |

参数文件里所有 `CHANGED` 注释都写明了改动原因，`MEASURE` 标出的是需要实测的值。改参数时请同步更新上表，以及 `tests/test_navigation_config.py`。
