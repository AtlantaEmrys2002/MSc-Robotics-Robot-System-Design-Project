# Gazebo simulation of the whole mission (`leo_mission_sim`)

Runs the real navigation and task stack (slam_toolbox, Nav2, explore_lite + coverage gate,
task scheduler with the start-up bin survey, perception bridge, target_viz) against a
simulated Team 8 Leo Rover in Gazebo Sim (Harmonic, ROS 2 Jazzy). Two parts of the robot are
replaced by SIMULATION-ONLY stand-ins until the team's versions exist:

| Real robot | In the simulation |
| --- | --- |
| Perception (Millicent): `/perception/detections` | `sim_detector`: red / green / blue regions in the simulated RGB-D image, distance from the depth image, "Cube" or "Bin" by size; same `DetectionArray` format (capture time + `camera_color_optical_frame`) |
| Arm (Mitesha): `/manipulate_object` | `sim_arm`: checks that a block / bin is within 250 mm (+ 80 mm) of the arm base, then moves the block in Gazebo (out of sight when picked, into the bin when placed); a bin of another colour fails (`WRONG BIN`) |
| Start button (Elkiya, RQ5.1) | `sim_start`: calls `/task_scheduler/start` once Nav2, the arm and the scheduler are ready |

Everything else is the same code as on the robot.

## What is simulated

* **Robot** (`urdf/leo_mission_sim.urdf.xacro`): the official Leo Rover description, an
  RPLIDAR A2M12 (`laser`, `/scan`, 360°, 0.2-12 m, scan plane about 0.23 m above
  the floor and 0.069 m ahead of the centre, as measured), an RGB-D camera at the front (`camera_link`, `camera_color_optical_frame`,
  69° horizontal field of view (D435 colour camera) as `explore_lite.yaml` assumes, `/camera/image`,
  `/camera/depth_image`, `/camera/camera_info`), an IMU, and the Leo diff drive (`/cmd_vel`).
  **Odometry comes from Gazebo's true pose** (OdometryPublisher: `odom -> base_footprint`
  on `/tf`, Gazebo `/odom` bridged as `/wheel_odom_with_covariance`, the LeoOS topic the
  navigation config uses). The diff drive's own wheel odometry over-counts every turn of this
  skid-steer robot in Gazebo, which rotated the SLAM map by 20-25° during the start-up bin
  survey and made every block and bin appear several times; it is not used. Rockers are
  fixed (flat floor). The myCobot is a visual placeholder above the lidar.
* **Arena** (turned into a world by `world_gen.py` at launch): about 6.2 × 5 m; three blocks
  (5 cm cubes) on podiums about level with the rover base; three open-top bins (red, green,
  blue) next to the start (A6, C4), with the measured size (0.206 m wide, 0.205 m tall,
  0.151 m opening). **The bins are lower than the lidar plane**, as on the real robot: they
  are not in the SLAM map; the camera locates them and the perception bridge gives them to
  Nav2 as obstacle points (`/perception_bridge/virtual_obstacles`, shown in the costmaps). Two layouts:
  * `config/layout.yaml` (default): **open**, one short wall, every gap at least 1.6 m. For
    checking the mission flow while the robot outline is still being sorted out (the robot
    got stuck at the narrow gaps of the other layout);
  * `config/layout_obstacles.yaml` (`obstacles:=true`): walls and boxes, all blocks hidden
    from the start, gaps down to about 0.65 m (RQ4.2.1 asks for a gap 100 mm wider than the
    robot, i.e. about 0.55 m). The robot starts at the origin facing +x; this is also the SLAM map
  origin, so map coordinates are Gazebo coordinates.

## Install (once)

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-leo-description ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-laser-filters
# or, from the workspace root: rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```

In the team repository, build from its root with `colcon build --base-paths ws_navigation`;
`leo_mission_sim` is in `ws_navigation/src/leo_mission_sim`.

Optional, for the markers in Gazebo: `python3-gz-transport13` (Python bindings of
gz-transport). Without it target_viz logs one warning and the markers are only in RViz.

## Run

```bash
export ROS_DOMAIN_ID=78          # never the real robot's domain
ros2 launch leo_mission_sim sim_mission.launch.py
```

Gazebo and RViz open; Nav2 starts after 5 s, the mission nodes after 8 s, and `sim_start`
presses start once Nav2 and the arm are ready (log: `Start: success=True, state
SURVEYING_BINS`). Then:

1. the robot turns on the spot at the start and registers the red, green and blue bins
   (`Registered the red bin ...`);
2. it explores; each block found is shown in RViz (cube = object_pose, arrow =
   approach_pose, dashed line to its bin);
3. it drives to the block, `sim_arm` picks it, it drives to the bin of the same colour and
   places it;
4. after the third block the scheduler publishes `/system/shutdown` and `sim_arm` logs what
   is in which bin (`SIM: shutdown received after ... delivered 3 of 3`).

Arguments: `obstacles:=true` (arena with narrow gaps), `rviz:=false`, `gz_gui:=false` (headless Gazebo, faster), `auto_start:=false`
(then `ros2 service call /task_scheduler/start std_srvs/srv/Trigger '{}'`),
`gazebo_markers:=false`, `explorer:=legacy`, `layout:=/path/to/other_layout.yaml`,
`arm:=auto|true|false` (the myCobot 280 Pi model with gripper from `mycobot_description`; `auto`,
the default, uses it when that package is built and sourced, otherwise a simple placeholder;
its joints take position commands on `/arm/joint1..6/cmd_pos` and `/arm/gripper_left|right/cmd_pos`).

Useful while it runs:

```bash
ros2 topic echo /task_scheduler/status          # mission state (JSON)
ros2 topic echo /perception/detections --once   # what the simulated camera reports
ls ~/.ros/target_log/ ~/.ros/nav_log/           # CSV logs of targets and drive events
```

## Changing the arena

Edit a copy of `config/layout.yaml` (obstacles, block and bin positions, sizes) and pass it
with `layout:=...`. `sim_arm` reads the same file, so the fake arm always knows where the
blocks and bins are. `ros2 run leo_mission_sim world_gen layout.yaml out.sdf` writes the world
file only (e.g. to open it in Gazebo by itself).

## Limits (simulation only)

* The detector is a simple colour threshold for the simulated lighting; it is not the
  team's perception and says nothing about real camera performance (RQ3.3).
* The fake arm does not move joints and the block is not shown on the robot while carried;
  RQ2 has to be tested with the real arm.
* Podiums and bins are below the lidar plane: only the camera sees them. Parking poses keep
  the footprint clear of them (`podium_radius_m`, `bin_radius_m`), and Nav2 avoids the ones
  already seen through the obstacle points. One that has not been seen yet is not avoided.
* **Arm position is the planned one**: the lidar is where it was measured (0.069 m ahead of
  `base_footprint`, scan plane about 0.23 m), and the arm base is above the body front (0.127 m
  ahead), reach 0.28 m (Mitesha); see perception-bridge.md for the measurements. The
  simulated arm also succeeds up to 5 cm beyond that reach, but its result then says
  `BEYOND REAL REACH by ... mm`: the real arm would not get there. Look for it in the log.
* The podiums (0.15 m) are an estimate: MEASURE their height against the lidar plane.
* Mast height, camera pose and arm placeholder are estimates (MEASURE once mounted, Elkiya).
* Odometry is ideal (no drift). The real wheel odometry will drift, mostly when turning; test
  the bin survey and the SLAM map on the robot (`ekf:=true` adds the IMU). To add drift here,
  set the xacro argument `odom_noise` (Gaussian noise on the velocities).
* Known exploration gap (also in the offline tests): explore_lite can blacklist a frontier
  whose centre is unreachable (e.g. at the end of a wall) and then skip the room behind it;
  see task-scheduling.md.

The simulated detector uses NumPy only (no OpenCV, no cv_bridge): the apt builds of those
are compiled against NumPy 1.x and fail to import where NumPy 2 was installed with pip.

## Tests without ROS

```bash
cd src/leo_mission_sim && python3 -m pytest test     # world generator, detector, fake arm
```
