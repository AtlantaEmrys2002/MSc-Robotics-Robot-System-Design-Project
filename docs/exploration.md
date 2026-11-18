# 搜索积木：explore_lite + 摄像头覆盖（RQ4.1.1）

## 现在用的是什么

探索默认使用 **explore_lite**，来自 [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2)。这是 ROS 里用得最广的 frontier 探索包（ROS 1 版 m-explore 的 ROS 2 移植，BSD 许可证，CI 在 Humble 和 Jazzy 上编译）。代码复制在 `src/third_party/m_explore_ros2`，`git pull` 之后可以和我们自己的包一起编译。

我们自己只写了前面的**覆盖门控节点** `explore_coverage`（`coverage_gate.py`、`coverage_gate_node.py`）。它负责两件事：一是把摄像头覆盖的信息告诉 explore_lite，二是在调度器和 explore_lite 之间转发暂停和恢复。

```mermaid
flowchart LR
    SLAM[/map<br/>slam_toolbox/] --> G[explore_coverage<br/>覆盖门控]
    TF[TF map→base_footprint] --> G
    S[调度器] -- /explore/resume --> G
    G -- /explore/coverage_map --> E[explore_lite]
    G -- /explore_lite/resume --> E
    E -- /explore/status --> G
    E -- NavigateToPose --> N[Nav2]
    G -. finish_input（只在 repeat_search: false） .-> S
```

旧的 Python 探索器还保留着，启动时加 `explorer:=legacy` 就能切回去。

## 为什么不能直接把 /map 给 explore_lite

explore_lite 会一直开向"已知区域和未知区域的交界"（frontier），直到地图上没有未知区域为止。但我们要找的是**积木**，积木是靠摄像头认出来的：

- RPLIDAR A2M12 能测到 12 m，站在起点附近就能把大半个场地建出来；
- 摄像头只能在几米内认出积木，而且只看前方。

离线测试在同一个模拟场地里比较了两种做法（摄像头朝前，视角 80°，雷达 12 m）：

| 给 explore_lite 的地图 | 结果 |
| --- | --- |
| 普通 SLAM 地图 `/map` | 雷达扫完就判定"探索完毕"，**没找齐三块** |
| 覆盖门控的地图 `/explore/coverage_map` | 3 块全部送达 |

（`tests/test_explore_lite.py`；旧探索器的同类测试在 `tests/test_mock_mission.py`。）

## 覆盖门控做了什么

1. **摄像头覆盖地图**：按机器人的位置和朝向，在摄像头视角（`camera_fov_deg`）和距离（`camera_range_m`）内做射线投射，碰到障碍物就停，记下"摄像头看过的格子"（`coverage.py`）。发给 explore_lite 的地图里，**雷达知道是空地、但摄像头还没看过**的格子标成未知。explore_lite 照常找 frontier，结果就是开去摄像头还没看过的地方。
2. **场地边界（可选）**：场地的大小和地图事先都不知道，所以默认**不设** `bounds`，完全靠雷达和 SLAM 扫到四周的**墙**来确定边界（2026-11-11 确认：实际场地四周用墙，不用网，因为雷达扫不到网；A3/A23：雷达能检测到障碍物）。模拟和离线测试也都不设边界。要注意两点：墙要比雷达扫描平面高，墙之间不能有雷达能穿过去的缝；否则雷达会看到墙外的实验室空间，explore_lite 可能想往外探索。`bounds` 参数保留作后备，填了以后，范围以外的格子会标成障碍。
3. **启动前不动**：explore_lite 一收到地图就开始探索。所以门控在调度器第一次要求探索之前不发地图，机器人在 `start` 之前不会动。
4. **暂停和恢复只在变化时转发**：explore_lite 暂停时会取消 Nav2 上**所有**目标，所以门控绝不重复发送暂停，避免把调度器自己的导航目标取消掉。调度器发出暂停后，还会等 `explore_pause_settle_sec` 再发自己的目标。
5. **搜完以后（RQ4.4.1）**：默认 `repeat_search: false`。explore_lite 报告 `exploration_complete`，说明能到的地方摄像头都看过了，门控就调用 `/task_scheduler/finish_input`，调度器停止搜索、返回起点（RQ4.4.1）。设为 `true` 时，门控会清空摄像头覆盖记录、重新发地图，1.5 s 后让 explore_lite 再搜一遍，一直搜到 20 分钟时限，日志里会显示 "Search pass N complete; searching again"。两种模式下，如果刚开始不到 `min_pass_sec` 就报告完成（比如地图还没准备好），都不算数，直接重试，连续 3 次才认为真的搜完了。

## 对 explore_lite 的改动（`LEO PATCH`）

详细说明见 `src/third_party/m_explore_ros2/UPSTREAM.md`。改动很少，其余都是原版代码。

| 改动 | 原因 |
| --- | --- |
| 新参数 `face_frontier`：目标朝向改为从机器人指向 frontier（原版固定朝向 yaw = 0） | 摄像头只看前方，到达时要朝着没看过的方向 |
| **修复原版 bug**：frontier 的第一个格子没有计入中心点，中心点按 size/(size+1) 的比例被拉向地图原点。例如 6 m 外一段 15 格的 frontier，中心点会偏差约 0.4 m | 目标点偏离 frontier，有时会落进墙里 |
| 单元测试改为可选编译（`-DEXPLORE_LITE_TESTS=ON`） | 实验室电脑经常缺 ament_lint 和 gtest 包，默认编译会失败 |

## 参数（`src/leo_task_scheduler/config/explore_lite.yaml`）

| 节点 | 参数 | 默认 | 说明 |
| --- | --- | --- | --- |
| explore_node | `costmap_topic` | `/explore/coverage_map` | **不要**改成 `/map`，原因见上文 |
| explore_node | `potential_scale` / `gain_scale` | 3.0 / 1.0 | 代价 = 3 × 距离 − 1 × frontier 长度，近的、大的优先 |
| explore_node | `min_frontier_size` | 0.3 m | 比这更短的 frontier 忽略。太大的话，小角落里的积木会被漏掉 |
| explore_node | `progress_timeout` | 30 s | 30 s 没有靠近目标，就把这个 frontier 拉黑 |
| explore_node | `planner_frequency` | 0.33 Hz | 每 3 s 重新挑一次最好的 frontier |
| explore_node | `return_to_init` | false | 返回起点由调度器负责（RQ4.4.1） |
| explore_node | `face_frontier` | true | 见上文的改动 |
| explore_coverage | `camera_range_m` | 2.0 | **待和 Millicent 确认**：能可靠认出积木的距离 |
| explore_coverage | `camera_fov_deg` | 80 | **待确认**：检测用摄像头的水平视角 |
| explore_coverage | `bounds` | 不启用 | 场地范围 `[x_min, x_max, y_min, y_max]`（地图坐标，原点是起点），**建议实测场地后设置** |
| explore_coverage | `repeat_search` | false | 见上文（RQ4.4.1） |

## 运行时怎么看

```bash
ros2 topic echo /explore_coverage/status   # 第几遍、覆盖比例、explore_lite 状态
ros2 topic echo /explore/status            # explore_lite 自己的状态
```

在 RViz 里：`/explore_coverage/markers` 显示摄像头看过的区域（绿色）；`/explore/frontiers` 显示 explore_lite 找到的 frontier（蓝点），每段中心有一个带编号的小球：`#1 GOAL`（绿）是当前目标，`#2`、`#3`… 按优先级排序，括号里是代价，红色 `X` 是被拉黑的；探索暂停或结束时这些标记会清空；`/explore/coverage_map` 是发给 explore_lite 的地图。

## 验证情况

- **离线**：explore_lite 的选点算法按原样移植成 Python 模型（`tests/explore_lite_model.py`，只用于测试），用它跑完整任务：
  - 三块全部送达；
  - 只用雷达地图会漏积木；
  - 有一块积木被围住、到不了时，会一直重复搜索，直到时限；
  - 中心点 bug 的复现和修复。
- **ROS 2 Jazzy**：GitHub Actions 在 `ros:jazzy-ros-base` 容器里编译 explore_lite 和我们的包，启动模拟任务，并要求最终状态是 `COMPLETED / all_delivered` （`.github/workflows/ros-jazzy.yml` ，`ci/e2e_mock_mission.py` ）。新旧两种探索器各跑一次。
- **实车**：还没有测试。

## 限制

- 覆盖记录假设摄像头装在车头朝前，并且视线和雷达平面一样会被障碍物挡住；低矮物体后面的积木可能被误判为"看过"。
- explore_lite 的黑名单在多遍搜索之间不会清空：已经证明到不了的 frontier，第二遍也不会再去。
- 模拟的 Nav2 是假的（A* 加直线运动）。在真车上，Nav2 对 frontier 目标的规划和恢复行为还需要实测。
