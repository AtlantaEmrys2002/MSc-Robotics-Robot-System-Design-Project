# Navigation interfaces

The "Confirmed" entries are based on the course documentation (UoM Leo Rover docs, Tasks 02/04/05/06) and a screenshot of `ros2 topic list` on LeoOS. Entries marked "to be checked" must be verified on the real robot with the commands below; afterwards update this table and the matching parameter file.

| Interface | Our value | Status / owner |
| --- | --- | --- |
| Ubuntu / ROS 2 distribution | 24.04 / Jazzy (LeoOS and NUC match) | Confirmed |
| ROS_DOMAIN_ID, network and RMW | Leo Rover, NUC and laptop on the same network with the same `ROS_DOMAIN_ID`; RMW is the Jazzy default (Fast DDS) | **To be agreed by the team**: with several Leos online in the lab, the default domain 0 mixes topics (mentioned in the course Networking docs). Suggest the whole team agrees on a dedicated ID and puts it in `~/.bashrc` |
| Global frame | `map` (published by slam_toolbox) | Confirmed (this design) |
| Odometry frame | `odom` | To be checked (see the odom → base_footprint row) |
| Base velocity topic and type | `/cmd_vel`, `geometry_msgs/msg/Twist` | Confirmed (Nav2 Jazzy outputs Twist by default) |
| Odometry topic | `/wheel_odom_with_covariance` (`nav_msgs/msg/Odometry`); LeoOS has **no** `/odom` topic | Topic confirmed; type to be checked |
| odom → base_footprint TF | Must be published by the base or an EKF | **To be checked**: if the base does not publish it, start navigation with `ekf:=true` to run robot_localization (`config/ekf.yaml`, fusing wheel odometry and `/imu/data_raw`); Nav2 then reads `/odometry/filtered` |
| Base frame | `base_footprint` (Leo URDF: base_footprint → base_link) | To be checked |
| Lidar | RPLIDAR A2M12, `view_rplidar_a2m12_launch.py` from `rplidar_ros`; topic `/scan`, frame `laser` | Model confirmed; frame_id to be checked |
| base_link → laser TF | Mounting position not decided | **Elkiya (HW)**: until the URDF includes the lidar, publish it temporarily with `publish_lidar_tf:=true` and the `lidar_*` arguments |
| Filtered scan | `/scan_filtered` (laser_filters, removes points on the robot body) | `laser_filter.yaml` in `leo_rover_navigation` |
| Map and map → odom | slam_toolbox online mapping, publishes `/map` and map → odom | For the final demo **Omer** starts it; navigation uses `slam:=false`. During drafting everyone may use their own SLAM (see below) |
| Outline, speed, acceleration | about 425 × 448 mm (including the arm's driving pose); linear speed ≤ 0.3 m/s, angular speed ≤ 1.2 rad/s, linear acceleration ≤ 1.0 m/s² | Outline **to be measured** (RQ1.1.1); speeds set in `nav2_params.yaml` |
| Localisation owner | slam_toolbox maps and localises (no AMCL) | **Omer** |
| Navigation action | `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`) | Used by the scheduler |

## Check commands

```bash
ros2 topic list -t
ros2 topic info /wheel_odom_with_covariance -v
ros2 topic echo /scan --once --field header      # frame_id
ros2 topic echo /scan --once --field range_min   # should be about 0.2
ros2 run tf2_ros tf2_echo odom base_footprint    # must print a transform
ros2 run tf2_ros tf2_echo base_link laser
ros2 run tf2_tools view_frames
```

## TF tree

```
map ──(slam_toolbox)──> odom ──(base/EKF)──> base_footprint ──(URDF)──> base_link ──(URDF or temporary static TF)──> laser
```

Each TF can have only one publisher. This design has no AMCL: map → odom is published only by slam_toolbox. If Omer starts SLAM separately, start navigation with `slam:=false`.

## Who starts SLAM (agreed with Omer, 2026-11-04)

| Stage | SLAM | Navigation launch |
| --- | --- | --- |
| Drafting / own tests | Everyone starts their own slam_toolbox | `slam:=true` (default), with `slam_toolbox_params.yaml` from `leo_rover_navigation` |
| Integration, final demo | **Omer** starts it; his parameters are the reference | `slam:=false` |

Only one slam_toolbox may run on the robot, otherwise there are two map → odom publishers. Align the parameters before integration.

## To confirm with teammates

- **Omer**: whether `scan_topic: /scan_filtered`, `min_laser_range: 0.2`, `max_laser_range: 12.0` and `base_frame: base_footprint` match his configuration.
- **Elkiya**: lidar mounting position (x/y/z/yaw) and the outline of the whole robot with the arm in its driving pose.
- **Real robot**: whether odom → base_footprint already has a publisher (if not, `ekf:=true`); IMU topic name and frame_id (`ekf.yaml` default `/imu/data_raw`).

## Acceptance

In RViz `/map` and `/scan_filtered` line up with the robot; TF is continuous while moving; a global path is generated; short-distance goals are reached; the robot stops or goes around obstacles; cancelling a goal stops it. Record the goal error, failure cases and the Git commit used.
