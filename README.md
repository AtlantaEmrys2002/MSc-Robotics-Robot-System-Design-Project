# Leo Rover Navigation & Task Scheduling

ROS 2 Jazzy / Ubuntu 24.04 小组项目：Leo Rover 导航与彩色物体取回任务调度。

## 当前内容

| 包 | 用途 |
| --- | --- |
| `src/leo_rover_navigation` | SLAM（slam_toolbox）+ Nav2 启动文件和 Leo Rover / A2M12 参数，不预先加载地图 |
| `src/leo_task_scheduler` | 任务调度器（探索 → 取积木 → 同色箱子 → 放完三块停车关机；没找齐返回起点；20 分钟时限）、探索（explore_lite + 摄像头覆盖门控）、perception bridge（检测 → 地图坐标 → 停车位置）、模拟世界 |
| `src/leo_task_interfaces` | 团队共用的检测消息、目标提交服务、箱子登记服务、机械臂 Action |
| `src/third_party/m_explore_ros2` | [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) 的 explore_lite（BSD），加少量修改，见其中的 UPSTREAM.md |

任务调度提供独立 Python 状态机和 ROS 2 适配器。视觉负责识别并提交目标；slam_toolbox 实时建图；Nav2 负责运动与避障；机械臂负责实际抓取、放置和携带状态确认。

**状态：已在实验室 ROS 2 Jazzy 电脑上编译通过，并跑通完整的模拟任务（2026-11-06）。探索换成 explore_lite 后，GitHub Actions 会在 ROS 2 Jazzy 容器里编译并跑完整模拟任务（2026-11-11）；离线测试全部通过。尚未进行 Gazebo 或实车联调。**
导航参数已按 Leo Rover（Jazzy、`/cmd_vel`、`/wheel_odom_with_covariance`）和 RPLIDAR A2M12 设置，标有 MEASURE 的外廓、雷达安装位置等仍需实测；积木和箱子的颜色与位置都不预设，由视觉在运行时报告。

## 不用 Gazebo，先看调度逻辑

在仓库根目录：

```bash
pip install pyyaml
PYTHONPATH=src/leo_task_scheduler python3 -m leo_task_scheduler.dry_run
PYTHONPATH=src/leo_task_scheduler python3 -m unittest discover -s tests -v
PYTHONPATH=src/leo_task_scheduler python3 -m unittest tests.test_mock_mission -v   # 只跑端到端模拟
```

这两条命令不启动 ROS、不连接机器人，适合暂时无法运行仿真的情况。测试同时检查导航参数是否仍与需求一致（见下表）。

## 需求与导航参数对照

| 需求 | 实现位置 | 状态 |
| --- | --- | --- |
| RQ4.1 不预先给地图 | `navigation.launch.py`：slam_toolbox + Nav2 `navigation_launch.py`，无 AMCL / map_server | 已配置，待实车 |
| RQ4.2.1 比车宽 100 mm 的间隙无接触 | footprint + 0.02 m padding + inflation | 已配置，待实测外廓 |
| RQ4.2.2 路径上障碍停车或绕行 | MPPI CostCritic（footprint）+ collision_monitor | 已配置，待实车 |
| RQ4.5.1 30 s 内移动不足 5 cm 即自救 | progress_checker + 默认行为树恢复动作 | 已配置，待实车 |
| RQ1.2.1 / RQ1.3.1 物体距机械臂 ≤ 250 mm | perception bridge 计算停车位置（approach.py）+ goal checker 0.08 m | 离线测试通过；**几何余量很小，需确认机械臂安装位置和展台尺寸** |
| RQ4.1.1 搜索直到找到三块 | explore_lite（m-explore-ros2）+ `explore_coverage` 摄像头覆盖门控（见 docs/exploration.md）；旧探索器 `explorer:=legacy` | 离线模拟和 Jazzy 模拟任务通过，待实车 |
| C2 20 分钟时限 | 调度器计时 `mission_time_limit_sec`，到时停止 | 离线测试通过，待实车 |
| RQ4.4.1 探索完仍未找齐则返回起点 | 覆盖门控报告搜索结束 → 调度器 RETURNING_HOME（`when_search_exhausted: return_home`） | 离线测试通过，待实车 |
| RQ4.3.1 箱子位置 | `~/register_bin`，未登记时开回起点区域等待 | 已完成（离线测试） |
| RQ4.4 / RQ4.4.2 / RQ5.2 放完第三块后停止导航并关机 | PLACING → SHUTTING_DOWN（`/system/shutdown`，`shutdown_on_complete: true`） | 离线测试通过，待实车 |
| RQ2.4 / RQ2.4.1 抓取失败最多再试 3 次，掉落后重新找 | 调度器 `max_pick_retries: 3`；放弃的积木记在 `given_up` | 离线测试通过；**需要机械臂端报告"夹爪为空"** |
| RQ2.1.2 机械臂收到机器人坐标系 F_R 下的位置 | 调度器发送前用 TF 转换到 `base_link` | 离线测试通过，待和 Mitesha 联调 |

## 文档

- [团队任务调度、接口与启动说明](docs/task-scheduling.md)
- [导航起步说明](docs/getting-started.md)
- [导航与 SLAM 接口表](docs/interfaces.md)
- [搜索积木：explore_lite + 摄像头覆盖](docs/exploration.md)
- [视觉 → 导航：perception bridge 与检测接口](docs/perception-bridge.md)
- [验证测试流程（RQ1 / RQ4，期末交通灯分析用）](docs/verification.md)
- [模拟任务（无机器人跑通整个流程）](docs/mock-mission.md)
- [参数说明与需求对照](config/README.md)
- [调试地图](maps/README.md)
- [代码文档（Doxygen，RQ8.2）](https://shine574269.github.io/leo-rover-navigation/)：根据代码中的 docstring 生成，推送到 main 后由 GitHub Actions 自动更新（`.github/workflows/doxygen.yml` ）。本地生成：`sudo apt install doxygen graphviz && doxygen Doxyfile` ，然后打开 `docs/doxygen/html/index.html`

## 课程依据

- [Task 8: Mapping and Navigation](https://github.com/UoMMScRobotics/UOMDocumentationForLeoRover/blob/main/Task08_Mapping_and_Navigation/MappingAndNavigation.md)
- 用户提供的 Design Requirements Analysis Coursework v2.0：自主取回彩色物体，并放入起点颜色匹配的储物箱。

仓库只覆盖该系统的部分功能，尚不构成完整自主取放系统。许可证待团队选定（package.xml 中 TODO）。

更新代码 
cd ~/leo_ws/leo-rover-navigation
git pull
rm -rf build install log
colcon build --symlink-install
