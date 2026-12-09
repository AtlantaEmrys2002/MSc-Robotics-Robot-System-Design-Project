# Getting started (SLAM + Nav2, ROS 2 Jazzy)

The robot does not load a map in advance (RQ4.1): slam_toolbox builds the map while driving, and Nav2 plans and avoids obstacles on the live map.

## 1. Check the environment

```bash
echo "$ROS_DISTRO"        # jazzy
lsb_release -d            # Ubuntu 24.04
ros2 topic list -t
```

Check the topics, TF and lidar with the commands in [interfaces.md](interfaces.md) and fill the results into its table.

## 2. Install dependencies and build

```bash
sudo apt update
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-laser-filters ros-jazzy-robot-localization python3-colcon-common-extensions
git clone https://github.com/Shine574269/leo-rover-navigation.git
cd leo-rover-navigation
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y   # also installs nav2_costmap_2d, map_msgs etc. for explore_lite
colcon build --symlink-install
source install/setup.bash
ros2 launch leo_rover_navigation navigation.launch.py --show-args
```

From the team repository instead (`ws_main/src/navigation_and_tasks`):

```bash
git clone https://github.com/AtlantaEmrys2002/MSc-Robotics-Robot-System-Design-Project.git team-repo
cd team-repo/ws_main
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/navigation_and_tasks/src --ignore-src -r -y
colcon build --symlink-install --base-paths src/navigation_and_tasks
source install/setup.bash
```

## 3. Start the robot and the lidar first

On the NUC (same ROS domain as the Leo Rover):

```bash
ros2 launch rplidar_ros rplidar_a2m12_launch.py   # the course docs use the view_ version, which also opens RViz
```

Check that `ros2 run tf2_ros tf2_echo odom base_footprint` prints a transform. If it does not, start navigation with `ekf:=true`: robot_localization fuses the wheel odometry and the IMU and publishes this TF (see `config/ekf.yaml`). If it already prints a transform, do not enable the EKF, otherwise there are two publishers.

## 4. Start SLAM + navigation

While the URDF has no lidar yet, publish the lidar TF from measured values:

```bash
ros2 launch leo_rover_navigation navigation.launch.py \
  publish_lidar_tf:=true lidar_x:=0.0 lidar_y:=0.0 lidar_z:=0.2 lidar_yaw:=0.0
```

Common arguments:

| Argument | Default | Notes |
| --- | --- | --- |
| `slam` | `true` | `true` for your own tests; for integration and the final demo Omer starts SLAM, so this must be `false` |
| `autostart` | `false` | After checking TF, scan and outline, press Startup in the RViz Nav2 panel, or set it to `true` |
| `use_laser_filter` | `true` | `/scan` → `/scan_filtered`, removes points on the robot body |
| `params_file` | `config/nav2_params.yaml` in the package | Use an absolute path for another parameter file |
| `use_sim_time` | `false` | `true` in simulation; needs `/clock` |
| `ekf` | `false` | Set to `true` only if LeoOS does not publish odom → base_footprint; Nav2 then reads `/odometry/filtered` |

Start RViz:

```bash
ros2 launch nav2_bringup rviz_launch.py
```

No 2D Pose Estimate is needed: the SLAM map origin is where the robot was at start-up, which is the mission start (RQ4.4).

## 5. Order of the first tests

1. Without navigation, look at `/scan_filtered`: no points on the robot body, all surrounding obstacles present.
2. Push the robot by hand or drive it slowly by remote control and check that `/map` grows normally without ghosting.
3. Activate Nav2 and give a Nav2 Goal within 1 m in open space.
4. Test the scenarios for each requirement and record the results:
   - Can it pass a gap 100 mm wider than the robot without contact (RQ4.2.1)?
   - Put a box on the path: does it stop or go around (RQ4.2.2)?
   - Block the robot: does it start recovering after 30 s (RQ4.5.1)?
   - Is the goal error ≤ 80 mm (prerequisite for RQ1.2.1 / RQ1.3.1)?

For every test, note the Git commit and any parameters you changed.

## 6. Checks without ROS

```bash
pip install pyyaml
PYTHONPATH=src/leo_task_scheduler python3 -m unittest discover -s tests -v
```

These tests only check that the parameters agree with the requirements (e.g. stuck threshold, minimum range, outline width); they do not show that navigation works on the real robot.
