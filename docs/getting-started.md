# 起步说明（SLAM + Nav2，ROS 2 Jazzy）

机器人不预先加载地图（RQ4.1）：slam_toolbox 边走边建图，Nav2 在实时地图上规划和避障。

## 1. 确认环境

```bash
echo "$ROS_DISTRO"        # jazzy
lsb_release -d            # Ubuntu 24.04
ros2 topic list -t
```

按 [interfaces.md](interfaces.md) 的核对命令检查话题、TF 和雷达，结果填进表里。

## 2. 安装依赖并构建

```bash
sudo apt update
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-laser-filters ros-jazzy-robot-localization python3-colcon-common-extensions
git clone https://github.com/Shine574269/leo-rover-navigation.git
cd leo-rover-navigation
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y   # 也会装 explore_lite 需要的 nav2_costmap_2d、map_msgs 等
colcon build --symlink-install
source install/setup.bash
ros2 launch leo_rover_navigation navigation.launch.py --show-args
```

## 3. 先启动机器人和雷达

在 NUC 上（与 Leo Rover 同一 ROS domain）：

```bash
ros2 launch rplidar_ros rplidar_a2m12_launch.py   # 课程文档用 view_ 版本，会同时开 RViz
```

检查 `ros2 run tf2_ros tf2_echo odom base_footprint` 有输出。如果没有，导航启动时加 `ekf:=true`：robot_localization 融合轮速里程计和 IMU，发布这段 TF（见 `config/ekf.yaml`）。如果已经有输出，不要开 EKF，否则会有两个发布者。

## 4. 启动 SLAM + 导航

URDF 里还没有雷达时，用测量值临时发布雷达 TF：

```bash
ros2 launch leo_rover_navigation navigation.launch.py \
  publish_lidar_tf:=true lidar_x:=0.0 lidar_y:=0.0 lidar_z:=0.2 lidar_yaw:=0.0
```

常用参数：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `slam` | `true` | 自己测试时用 `true`；联调和最终展示由 Omer 启动 SLAM，这里必须设为 `false` |
| `autostart` | `false` | 核对完 TF、扫描、外廓后，在 RViz Nav2 面板点 Startup，或改为 `true` |
| `use_laser_filter` | `true` | `/scan` → `/scan_filtered`，去掉车身上的点 |
| `params_file` | 包内 `config/nav2_params.yaml` | 换参数文件时用绝对路径 |
| `use_sim_time` | `false` | 仿真时设为 `true`，并且要有 `/clock` |
| `ekf` | `false` | 只在 LeoOS 没有发布 odom → base_footprint 时设为 `true`；Nav2 随之改读 `/odometry/filtered` |

启动 RViz：

```bash
ros2 launch nav2_bringup rviz_launch.py
```

不需要 2D Pose Estimate：SLAM 的地图原点就是启动时机器人所在的位置，也就是任务起点（RQ4.4）。

## 5. 第一次测试的顺序

1. 不开导航，只看 `/scan_filtered`：车身上不应有点，周围障碍都在。
2. 手动推车或低速遥控，看 `/map` 是否正常增长、不重影。
3. 激活 Nav2，在空旷处用 Nav2 Goal 给 1 m 以内的目标。
4. 依次测试需求对应的场景，并记录结果：
   - 比车宽 100 mm 的间隙能否无接触通过（RQ4.2.1）
   - 在路径上放一个箱子，看它是否停车或绕开（RQ4.2.2）
   - 把车挡住，看 30 秒后是否开始自救（RQ4.5.1）
   - 到点误差是否 ≤ 80 mm（RQ1.2.1 / RQ1.3.1 的前提）

每次测试都记下当时的 Git 提交，以及改过的参数。

## 6. 不装 ROS 也能做的检查

```bash
pip install pyyaml
PYTHONPATH=src/leo_task_scheduler python3 -m unittest discover -s tests -v
```

这些测试只检查参数和需求是否一致（例如卡住阈值、最小测距、外廓宽度），不代表导航能在实车上运行。
