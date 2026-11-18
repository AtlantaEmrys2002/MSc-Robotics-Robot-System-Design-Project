# 模拟任务：没有机器人也能跑通整个流程

模拟世界 `mock_world` 用假的 SLAM 地图、TF、Nav2、机械臂和摄像头检测，替代真实模块；**调度器、探索（explore_lite + 覆盖门控）和 perception bridge 用的是真代码**。它可以在组员的模块完成之前，先检查接口和整个任务流程。

**只用于模拟。** 模拟节点会提供假的 `/navigate_to_pose` 和 `/manipulate_object`，绝不能和真实的 Leo Rover 在同一个 ROS domain 里运行。

## 不装 ROS：离线端到端测试

```bash
pip install pyyaml
PYTHONPATH=src/leo_task_scheduler python3 -m unittest tests.test_mock_mission -v
PYTHONPATH=src/leo_task_scheduler:tests python3 -m unittest tests.test_explore_lite -v   # explore_lite 版本
```

测试会跑完整任务：探索未知场地 → 发现积木（随机颜色，检验代码不依赖具体颜色）→ 经过跟踪和停车位置规划后上报 → 登记箱子 → 逐块送达 → 放完第三块后停车（RQ4.4.2）。已经放进箱子里的积木、机械臂上抓着的积木都还看得见，用来检验它们不会被重复上报。另外还测试了几种情况：一块积木被围住、到不了时，探索完后返回起点（RQ4.4.1，`test_explore_lite.py`）；可选的"一直搜到时限"模式；只用雷达探索时会漏掉积木。

## 在 ROS 2 Jazzy 上运行

```bash
export ROS_DOMAIN_ID=77          # 每个终端都设置，避开真车
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
ros2 launch leo_task_scheduler mock_mission.launch.py rviz:=true
```

`rviz:=true` 会同时打开 RViz（不需要看画面时可以去掉）。`layout:=l_shape` 或 `layout:=irregular` 换成 L 形或不规则（斜墙、有凹口）的场地，默认 `square`。机器人事先都不知道场地形状。默认用 explore_lite 探索；加 `explorer:=legacy` 可以换回旧的 Python 探索器，方便对比。

另开一个终端：

```bash
export ROS_DOMAIN_ID=77 && source install/setup.bash
ros2 service call /task_scheduler/start std_srvs/srv/Trigger '{}'
ros2 topic echo /task_scheduler/status         # 调度器状态
ros2 topic echo /explore_coverage/status       # 探索状态（第几遍、覆盖比例）
```

## 在 RViz 里能看到什么

| 画面上的东西 | 含义 |
| --- | --- |
| 灰色 / 白色 / 黑色地图 | 雷达已经扫到的区域（白 = 空地，黑 = 墙或障碍，灰 = 还没扫到），相当于 SLAM 建出的地图 |
| **绿色半透明格子** | **摄像头已经看过的区域**。探索器的目标就是让能到达的空地都变绿 |
| 蓝色点 | explore_lite 找到的 frontier：摄像头**看过和没看过**的地面之间的交界（不是雷达地图的边缘，所以可能出现在已经建好图的空地中间） |
| 小球 + 编号 | 每段 frontier 的中心。`#1 GOAL`（绿色）是车正在去的目标，`#2`、`#3`…（灰色）按优先级排下去，括号里是代价（越小越优先）；红色 `X` 是被拉黑的 |
| 青色矩形 | 机器人外廓（425 × 448 mm） |
| 黄色三角形 | 摄像头的视野（2.5 m，80°） |
| 彩色小方块 / 球 / 圆柱，上方有文字 | 积木（颜色就是它的 HSV），文字是形状；被抓起后显示 carried，放进箱子后显示 delivered |
| 半透明大方块 | 箱子 |
| 坐标轴 `map`、`base_footprint` | 地图原点（起点）和机器人当前的位置 |

观看的顺序大概是这样：机器人先原地转一圈，往外探索；地图（白色）扩展得很快，绿色区域则跟着摄像头慢慢铺开。看到积木后，explore_lite 暂停，机器人开过去抓取，再开回起点找箱子、放下，然后继续探索。

模拟的 Nav2 会先在真实地图上用 A* 规划一条**绕开墙和展台**的路线（按车半径 0.2 m 留出余量），再沿这条折线开过去，所以不会再"穿墙"。它用的是模拟场地的真实地图，不是 SLAM 建出来的地图，路线也比真实 Nav2 粗糙，只用来看流程。

预期结果：调度器最终进入 `COMPLETED`，`outcome` 为 `all_delivered`，`completed` 里有三个 ID（代码不依赖具体颜色，所以是 `hue_029_1` 这样的色相标签），机器人放完最后一块后**原地停下**，不开回起点；日志里会出现 "the real robot would shut down now"（模拟中 `shutdown_on_complete: true`，只打印日志）。

## 转向时的目标位置和当前位置（给硬件组）

`nav_logger` 节点会在终端 A 里打印每次方向变化时的位置，模拟和实车（`mission.launch.py`）都会启动它：

```
[nav_logger]: GOAL current (0.00, 0.00, 0 deg) -> target (2.40, 1.10, 25 deg) dist 2.64 m bearing +25 deg
[nav_logger]: TURN current (0.00, 0.00, 31 deg) -> target (2.40, 1.10, 25 deg) dist 2.64 m bearing -6 deg turned +31 deg
[nav_logger]: STOP current (2.40, 1.10, 25 deg) -> target (2.40, 1.10, 25 deg) dist 0.00 m bearing +0 deg
```

- **GOAL**：收到新的导航目标；
- **TURN**：车头方向比上一行变化了 `turn_threshold_deg`（默认 30°）以上，原地转也算；
- **STOP**：车停下来，静止超过 1 s；
- **STATE**：任务阶段变了，比如从 exploring 变成 going_to_block；
- 每行最后的 `[...]` 是当时的**任务阶段**，后面跟着是否抓着积木（`carrying`）和正在处理的积木 ID。阶段有：`idle` 待机、`exploring` 探索、`going_to_block` 发现积木后开过去、`picking` 抓取、`carrying_to_bin` 拿着积木去箱子、`carrying_to_start_area` 拿着积木回起点区域找箱子、`looking_for_bin` 原地转圈找箱子、`placing` 放积木、`returning_home` 返回起点、`finished` 结束、`stopped` / `error`；
- `current` 是车当前的位置 (x, y) 和朝向，`target` 是导航目标的位置和朝向，都是地图坐标（米，原点是起点）；`dist` 是到目标的直线距离；`bearing` 是目标相对于车头的方向（正数在左，负数在右）；`turned` 是这次转了多少度。

同样的数据会写进 `~/.ros/nav_log/nav_<日期>_<时间>.csv`（每次启动一个文件），可以直接用 Excel 打开分析。列依次是：`time_s`、`event`、`status`（任务阶段）、`carrying`（yes / no）、`block`（积木 ID）、当前 x / y / 朝向、目标 x / y / 朝向、`distance_m`、`bearing_to_target_deg`、`turned_deg`。参数在 `config/nav_logger.yaml`：转多少度记一次（`turn_threshold_deg`）、CSV 存在哪（`csv_dir`，设为 `""` 就不写文件）。

目标位置取自 Nav2 发布的全局路径 `/plan` 的最后一个点，所以不管目标是调度器发的还是 explore_lite 发的，都能记下来。模拟世界也会发布 `/plan`。

## 模拟世界（`mock_world_model.py`）

- 场地 8 × 8 m，四周是墙（雷达扫得到，和实际场地一样），起点在地图原点、朝 +x；探索器**不知道**场地大小（不设 `bounds`），边界完全靠雷达扫到的网；场地里有几堵墙，挡住了从起点看过去的部分积木（A19、C3）；
- 三块积木放在展台上，三个箱子在起点附近，没有排成一条直线（C4）；
- **积木颜色随机**：真实比赛的颜色已选定为红、绿、蓝，但代码不依赖具体颜色，所以模拟每次启动随机选三种颜色来检验这一点，色相彼此至少相差 40°；大约每四次有一次，其中一块是白色或黑色。箱子和对应积木的色相相同，但更哑光（饱和度和亮度更低），箱子的排列顺序也随机。终端 A 开头会打印这次的颜色，例如 `MOCK colours (seed 4187; ...)`。想重复某一次的颜色，就把 `colour_seed` 设成那次打印的数字；想用固定的橙、紫、黄三色，就设 `block_colours: fixed`；
- **地图不提前加载**：模拟世界自己知道整个场地（不然没法模拟），但发布到 `/map` 的只有雷达到目前为止扫到的部分，外加一圈未知格子，并且随着探索不断变大，和 slam_toolbox 一样。场地的大小、形状、边界在哪，机器人都只能从这张逐渐扩展的地图里得知；
- 雷达：12 m 射线投射；摄像头：2.5 m、朝前 80°，有遮挡判断，按 5 Hz 在 `/perception/detections` 上发布检测结果（机器人坐标系）；
- 假 Nav2：目标点在空地并且有路可走，就用 A* 规划绕墙路线，沿折线开过去（0.5 m/s）；目标点在障碍物里、或者被围住没有路，就失败。新目标会顶替正在执行的旧目标，和 Nav2 的行为一样；
- 假机械臂：按颜色找最近的积木或同色箱子，0.6 m 以内才会成功（真实机械臂也是靠近后重新识别，所以不依赖调度器的 ID）。

## 没有模拟的部分

沿路径的运动和碰撞、传感器噪声、SLAM 漂移和回环、真实的识别误差。模拟能证明的是**流程和接口**是对的，不能证明避障、定位或抓取在实车上可行。

来源：移植自 PR #1 的 `mock_world.py`。原版在 rclpy 的 Action 回调里使用 `asyncio.sleep`，rclpy 执行器不支持，现已改为多线程执行器加普通等待；原版通过 JSON 话题驱动另一套状态机，现在改为发布团队的 `DetectionArray` 接口，由真实的 perception bridge 处理。
