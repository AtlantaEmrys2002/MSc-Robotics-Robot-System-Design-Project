# 团队任务调度（ROS 2 Jazzy）

## 范围与状态

调度器负责整个任务的流程，行为按已提交的 DR 表（2026_11_09 版）实现：

- 边探索边找积木 → 取回 → 放进同色箱子；
- 放完第三块后**停止导航**（此时就在起点旁的箱子边，RQ4.4 / RQ4.4.2），然后关机（RQ5.2 / RQ5.2.1）；
- 场地探索完了还没找齐三块：**停止搜索，返回起点**（RQ4.4.1）；
- 抓取失败时**最多再试 3 次**，仍失败就放弃这块、继续搜索（RQ2.4.1）；搬运途中积木掉了，就重新找它、再抓（RQ2.4）；
- 无论在做什么，**20 分钟（C2）**一到就停止。

可选开关：`return_home_when_done: true` 让机器人放完最后一块后再开回起点；`when_search_exhausted` 决定探索完仍未找齐时怎么做：`return_home`（默认，返回起点，RQ4.4.1）、`stop`（原地停下）、`keep_searching`（加上探索的 `repeat_search: true`，一直搜到时限）。

一次只搬一个物体，目标按 FIFO 顺序处理。不假设视觉或机械臂已经实现；本地验证包括纯 Python 测试和模拟回调，不包括 ROS 2 编译、Gazebo、Nav2 或机械臂联调。

| 包 | 作用 |
| --- | --- |
| leo_task_interfaces | 目标消息、目标提交服务、箱子登记服务、抓取/放置 Action |
| leo_task_scheduler | 调度状态机、Nav2 Action 客户端、机械臂 Action 客户端、探索开关 |

## 状态流转

```mermaid
flowchart TD
    A[IDLE] -->|start| S[SEARCHING<br/>探索中]
    S -->|收到目标| N1[NAVIGATING_TO_OBJECT]
    N1 --> P[PICKING]
    P -->|箱子已登记| N2[NAVIGATING_TO_BIN]
    P -->|箱子未登记| BA[NAVIGATING_TO_BIN_AREA<br/>开回起点区域]
    BA --> W[WAITING_FOR_BIN<br/>原地每次转 45° 找箱子]
    W -->|视觉登记箱子| N2
    N2 --> PL[PLACING]
    PL -->|还没放满| S
    PL -->|已放 expected_targets 块| SD[SHUTTING_DOWN<br/>停止导航并关机]
    SD --> C[COMPLETED<br/>all_delivered]
    S -->|探索完仍未找齐| RH[RETURNING_HOME<br/>返回起点]
    RH --> C2[COMPLETED<br/>search_exhausted]
    P -->|抓取失败，夹爪确认为空<br/>最多再试 3 次| P
    P -->|3 次都失败：放弃这块| S
    PL -->|积木掉了| S
    S -.->|20 分钟到（任何状态）| T[COMPLETED<br/>time_limit]
    N1 & N2 & BA -->|重试耗尽| E[ERROR]
    P & PL -->|携带状态不确定| E
    W -->|等待超时| E
```

| 需求 | 调度器行为 |
| --- | --- |
| RQ4.1.1 搜索直到找到三块 | SEARCHING 时恢复探索器；收到目标后先暂停探索，再导航 |
| RQ4.3 先取物块再去同色箱子 | NAVIGATING_TO_OBJECT → PICKING → NAVIGATING_TO_BIN → PLACING |
| RQ4.3.1 记录箱子位置 | `~/register_bin` 保存箱子中心和停车位姿；未登记时开回起点区域，原地每次转 45° 找箱子 |
| RQ4.4 / RQ4.4.2 放完第三块后停止导航 | PLACING → SHUTTING_DOWN → COMPLETED（`all_delivered`）；停在起点旁的箱子边 |
| RQ5.2 / RQ5.2.1 完成后关机 | SHUTTING_DOWN 在 `/system/shutdown` 上发消息（`shutdown_on_complete: true`） |
| RQ4.4.1 探索完仍未找齐则返回起点 | 探索器报告"没有未探索区域" → 停止搜索 → RETURNING_HOME → COMPLETED（`search_exhausted`）；已排队或手上的积木先送完 |
| RQ2.4 / RQ2.4.1 抓取失败重试 | 机械臂报告失败且夹爪确认为空：再发 pick，最多 `max_pick_retries`（3）次；仍失败则放弃这块（`given_up`），继续搜索。放置时积木掉了（失败且夹爪为空）：回到 SEARCHING，视觉再次报告后重新抓。放置失败但仍抓着：最多再试 3 次 |
| RQ2.1.2 机械臂收到 F_R 坐标 | 发给机械臂的积木和箱子位置转换到 `base_link`（`manipulator_input_frame`） |
| RQ5.4 / RQ8.1 显示当前状态 | 每次状态变化都写日志 "State: A -> B"；`~/status` 话题持续发布 |
| C2 20 分钟时限 | 从 start 开始计时（`mission_time_limit_sec: 1200`）；到时任何状态都停止：取消 Nav2/机械臂目标、暂停探索，`outcome: time_limit` |

任意阶段都可以请求 stop，进入锁定的 STOPPED。不存在自动重启、跳过抓取确认或无限重试。导航失败最多额外重试 `max_nav_retries` 次；抓取和放置按上表有限次重试；服务器超时、通信异常、动作超时，以及机械臂报告"不确定是否抓着"时直接进入 ERROR。进入 STOPPED/ERROR 时会暂停探索器。

时限到达时，如果机械臂正在抓或放，携带状态记为"未知"（`holding_object: null`），需要人工确认。

## 颜色：已选定红、绿、蓝，但代码不依赖具体颜色

团队选定的积木颜色是红色、绿色和蓝色（箱子同色），但代码里没有写死这三种颜色，换成别的颜色也能工作。视觉报告的是 HSV 数值，由 perception bridge 按色相分组，生成 `hue_014` 这样的颜色标签（见 [perception-bridge.md](perception-bridge.md)）。调度器接受任何颜色标签，积木送到**标签相同**的箱子（不区分大小写、忽略首尾空格）。实际上 perception bridge 给每块积木的颜色字段填的是积木自己的 ID，并按颜色相似度为它选出一个箱子、用同一个 ID 登记，所以即使光照让颜色偏移、两种颜色分进同一组也没关系（见 [perception-bridge.md](perception-bridge.md)）。`colors` 参数只在想限制可接受的标签时才设置。

## 排队太久的积木

送一块积木时，视觉可能已经看到并提交了下一块。轮到它时，如果检测时间已经超过 `target_max_age_sec`，调度器会**放弃这个目标、继续搜索**，不再报错停机。视觉下次看到它时，用同一个 ID 重新提交即可。所以视觉应该在看到积木时持续上报，重复提交会被拒绝，不影响任务。

## 不用 ROS 或 Gazebo，先看运行逻辑

```bash
PYTHONPATH=src/leo_task_scheduler python3 -m leo_task_scheduler.dry_run              # 完整任务
PYTHONPATH=src/leo_task_scheduler python3 -m leo_task_scheduler.dry_run --missing    # 只找到两块
PYTHONPATH=src/leo_task_scheduler python3 -m leo_task_scheduler.dry_run --fail pick  # 抓取失败
PYTHONPATH=src/leo_task_scheduler python3 -m unittest discover -s tests -v
```

演示模拟的是：探索、发现积木、途中登记箱子、送达、停车。`--missing` 模拟只找到两块、一直搜到时限。它只模拟动作结果，不模拟运动、传感器、抓取或避障。

## 团队接口

### 视觉（Millicent）→ perception bridge → 调度器

视觉模块只需要发布检测结果（`/perception/detections`，`DetectionArray`）。转换坐标、合并成稳定 ID、计算停车位置，以及调用下面两个服务，都由 `perception_bridge` 完成，见 [perception-bridge.md](perception-bridge.md)。

调度器的两个服务（测试时也可以手动调用）：

- `/task_scheduler/submit_target`（`SubmitTarget`）：`object_id`、`color`、`object_pose`、`approach_pose`；
- `/task_scheduler/register_bin`（`RegisterBin`）：`color`、`bin_pose`（箱口中心）、`approach_pose`。

位姿都是 `geometry_msgs/PoseStamped`，frame_id 为 `map`，带真实检测时间戳，只接受平面位姿（z=0，只有 yaw）。`approach_pose` 是底盘停车位姿，不是物体位置。箱子可以重复登记来刷新位置，但正在开往或正在放入某个箱子时，不接受这个箱子的新位置。如果抓到积木时对应颜色的箱子还没登记，机器人会开回起点区域，原地每次转 45° 寻找，每个方向停 `look_dwell_sec`（默认 2 s），让视觉有时间确认箱子，超过 `bin_wait_timeout_sec` 仍未找到就进入 ERROR。

### 探索（explore_lite + `explore_coverage`，见 [exploration.md](exploration.md)）

- 调度器在 `/explore/resume`（`std_msgs/Bool`）上发 `true` 恢复探索、发 `false` 暂停。覆盖门控收到后转给 explore_lite（`/explore_lite/resume`），只在状态变化时转发。暂停后调度器要等 `explore_pause_settle_sec`（默认 1 s）再发自己的 Nav2 目标，因为 explore_lite 暂停时会取消 Nav2 上的所有目标。
- 默认（`repeat_search: false`，RQ4.4.1）：explore_lite 报告没有 frontier 了，门控就调用 `/task_scheduler/finish_input`（`std_srvs/Trigger`），调度器停止搜索、返回起点（`when_search_exhausted: return_home`）。
- `repeat_search: true` 时，门控自己开始下一遍搜索，不通知调度器（配合 `when_search_exhausted: keep_searching`，一直搜到时限）。
- 旧的 Python 探索器（`explorer:=legacy`）使用同样的接口。

### Navigation（Nav2）

使用标准 `nav2_msgs/action/NavigateToPose`，默认 `/navigate_to_pose`。调度器每次发送 map 坐标下的底盘位置和朝向；路径、控制、恢复行为和避障由 Nav2 负责。起点就是 SLAM 地图原点 `home_pose: [0, 0, 0]`。调度器不启动 Nav2，也不直接发布 cmd_vel。

### 机械臂（Mitesha）

机械臂同学实现 `leo_task_interfaces/action/ManipulateObject` 的服务器，默认 `/manipulate_object`。

| 字段 | 含义 |
| --- | --- |
| operation | `pick` 或 `place` |
| target | 当前物体 ID、颜色分组、**形状**（Pyramid / Cuboid / Cube / Sphere，来自视觉）、平面参考位置、抓取停车位姿 |
| bin_approach_pose | 对应箱子的底盘停车位姿，**不是机械臂释放位姿** |
| bin_pose | **新增**：箱口中心（来自 RegisterBin）。`pick` 时如果箱子还没登记，这两个位姿为空（frame_id 为 ""） |
| result.success | 抓取或放置是否成功 |
| result.holding_known | 是否可靠确认了当前携带状态 |
| result.holding_object | holding_known=true 时，说明是否仍携带物体 |
| result.message | 结果或失败原因 |

Action 状态为 SUCCEEDED 且 success=true 才可能继续；pick 后必须确认 holding_known=true 且 holding_object=true；place 后必须确认 holding_known=true 且 holding_object=false。机械臂端负责近距离重识别、三维抓取和放置位姿、可达性、轨迹及携带状态验证，支持 Action 取消，并在成功返回前收回到适合行驶的姿态。

### 坐标系（RQ2.1.2）

发给机械臂的 `target.object_pose` 和 `bin_pose` 在发送时用 TF 转换到机器人坐标系 F_R（`base_link`，底盘中心，A11），机械臂端再转换到 F_M。停车位姿（`approach_pose`、`bin_approach_pose`）仍是 `map` 坐标。机械臂端要求坐标是其他坐标系时，修改 `manipulator_input_frame`；设为空字符串，就按 `map` 坐标发送。

### 关机（RQ5.2 / RQ5.2.1）

放完最后一块后进入 SHUTTING_DOWN，在 `/system/shutdown`（LeoOS，`std_msgs/Empty`）上发消息让 Leo Rover 关机。实车配置 `scheduler.example.yaml` 里 `shutdown_on_complete: true`；在台架上调试时改成 false，就只停车、写日志。

## 在 Jazzy 上构建和启动

实车上用一条命令同时启动调度器、探索（explore_lite + 覆盖门控）和 perception bridge（需要先启动驱动、雷达、SLAM 和 Nav2）：

```bash
ros2 launch leo_task_scheduler mission.launch.py
```

没有机器人时，可以用模拟世界跑完整任务，见 [mock-mission.md](mock-mission.md)。

单独启动调度器：

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 run leo_task_scheduler scheduler --ros-args \
  --params-file /absolute/path/to/scheduler.yaml
```

参数见包内 `config/scheduler.example.yaml`，`expected_targets` 是 3（C10），颜色不需要配置。仿真时加 `-p use_sim_time:=true`。

节点启动后停在 IDLE，不会自动运动：

```bash
ros2 service call /task_scheduler/start std_srvs/srv/Trigger '{}'
ros2 topic echo /task_scheduler/status
ros2 service call /task_scheduler/finish_input std_srvs/srv/Trigger '{}'   # 模拟"搜索完毕"
ros2 service call /task_scheduler/stop std_srvs/srv/Trigger '{}'
```

stop 只是软件层面的取消请求，服务返回不代表机器人已经停下，必须确认底盘和机械臂实际停止，它也不是硬件急停。ERROR/STOPPED 状态不接受重新 start；状态只保存在内存里，重启前要人工核对哪些物体已经送达。

## 接口变更须知

- `ManipulateObject.action` 新增了 `bin_pose` 字段，机械臂端要重新编译接口。
- 新增 `RegisterBin.srv`。
- 状态名 `WAITING_FOR_TARGETS` 改为 `SEARCHING`。
- 颜色不再需要预先配置；`colors` 参数默认不设置。
- `Target.msg` 新增 `shape` 字段（视觉报告的形状），机械臂抓取时可用。
- 检测接口改为 Millicent 的格式（HSV 颜色 + 形状 type），见 [perception-bridge.md](perception-bridge.md)。
