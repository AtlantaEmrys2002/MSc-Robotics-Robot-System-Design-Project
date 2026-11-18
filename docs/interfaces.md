# 导航接口对接

"已确认"一栏的依据是课程文档（UoM Leo Rover 文档 Task 02/04/05/06）和 LeoOS 的 `ros2 topic list` 截图。"待实测"的项要在实车上用下面的命令核对，核对后更新本表和对应参数文件。

| 接口 | 本组取值 | 状态 / 负责人 |
| --- | --- | --- |
| Ubuntu / ROS 2 发行版 | 24.04 / Jazzy（LeoOS 与 NUC 一致） | 已确认 |
| ROS_DOMAIN_ID、网络与 RMW | Leo Rover、NUC、笔记本在同一网络，用同一个 `ROS_DOMAIN_ID`，RMW 用 Jazzy 默认（Fast DDS） | **待团队商定**：实验室里多台 Leo 同时在线时，默认 domain 0 会串话题（课程 Networking 文档提到），建议全组约定一个专用 ID 写进 `~/.bashrc` |
| 全局坐标系 | `map`（slam_toolbox 发布） | 已确认（本方案） |
| 里程计坐标系 | `odom` | 待实测（见 odom → base_footprint 一行） |
| 底盘速度话题及类型 | `/cmd_vel`，`geometry_msgs/msg/Twist` | 已确认（Nav2 Jazzy 默认输出 Twist） |
| 里程计话题 | `/wheel_odom_with_covariance`（`nav_msgs/msg/Odometry`）；LeoOS **没有** `/odom` 话题 | 话题已确认；类型待实测 |
| odom → base_footprint TF | 需由底盘或 EKF 发布 | **待实测**：若底盘没有发布，导航用 `ekf:=true` 启动 robot_localization（`config/ekf.yaml`，融合轮速里程计和 `/imu/data_raw`），Nav2 改读 `/odometry/filtered` |
| 底盘坐标系 | `base_footprint`（Leo URDF：base_footprint → base_link） | 待实测 |
| 激光雷达 | RPLIDAR A2M12，`rplidar_ros` 的 `view_rplidar_a2m12_launch.py`；话题 `/scan`，frame `laser` | 型号已确认；frame_id 待实测 |
| base_link → laser TF | 安装位置未定 | **Elkiya（HW）**：URDF 加入雷达前，用 `publish_lidar_tf:=true` 和 `lidar_*` 参数临时发布 |
| 过滤后扫描 | `/scan_filtered`（laser_filters，去掉车身点） | 本仓库 `laser_filter.yaml` |
| 地图与 map → odom | slam_toolbox 在线建图，发布 `/map` 和 map → odom | 最终展示由 **Omer** 启动；导航用 `slam:=false`。草稿阶段各自可用自己的 SLAM（见下文） |
| 外廓、速度、加速度 | 约 425 × 448 mm（含机械臂行驶姿态）；线速度 ≤ 0.3 m/s、角速度 ≤ 1.2 rad/s、线加速度 ≤ 1.0 m/s² | 外廓**待实测**（RQ1.1.1）；速度已设在 `nav2_params.yaml` |
| 定位负责人 | slam_toolbox 建图并定位（不使用 AMCL） | **Omer** |
| 导航 Action | `/navigate_to_pose`（`nav2_msgs/action/NavigateToPose`） | 调度器使用 |

## 核对命令

```bash
ros2 topic list -t
ros2 topic info /wheel_odom_with_covariance -v
ros2 topic echo /scan --once --field header      # frame_id
ros2 topic echo /scan --once --field range_min   # 应约为 0.2
ros2 run tf2_ros tf2_echo odom base_footprint    # 必须有输出
ros2 run tf2_ros tf2_echo base_link laser
ros2 run tf2_tools view_frames
```

## TF 树

```
map ──(slam_toolbox)──> odom ──(底盘/EKF)──> base_footprint ──(URDF)──> base_link ──(URDF 或临时静态 TF)──> laser
```

每条 TF 只能有一个发布者。本方案没有 AMCL：map → odom 只由 slam_toolbox 发布。如果 Omer 单独启动 SLAM，导航启动时要加 `slam:=false`。

## SLAM 由谁启动（与 Omer 约定，2026-11-04）

| 阶段 | SLAM | 导航启动 |
| --- | --- | --- |
| 草稿 / 各自测试 | 各自启动自己的 slam_toolbox | `slam:=true`（默认），用本仓库的 `slam_toolbox_params.yaml` |
| 联调、最终展示 | **Omer** 启动，以他的参数为准 | `slam:=false` |

同一台机器人上只能运行一个 slam_toolbox，否则会有两个 map → odom 发布者。联调前先对齐参数。

## 需要组员确认

- **Omer**：`scan_topic: /scan_filtered`、`min_laser_range: 0.2`、`max_laser_range: 12.0`、`base_frame: base_footprint` 是否和他的配置一致。
- **Elkiya**：雷达安装位置（x/y/z/yaw），以及机械臂行驶姿态下的整车外廓。
- **实车**：odom → base_footprint 是否已有发布者（没有则 `ekf:=true`）；IMU 话题名和 frame_id（`ekf.yaml` 默认 `/imu/data_raw`）。

## 验收

RViz 中 `/map`、`/scan_filtered` 与机器人重合；移动时 TF 连续；能生成全局路线；短距离目标可到达；出现障碍能停车或绕行；取消目标能停止。记录到达误差、失败场景和当时的 Git 提交。
