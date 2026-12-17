"""Whole mission in Gazebo Sim (Harmonic) with the real navigation and task stack.

    ros2 launch leo_mission_sim sim_mission.launch.py

Starts:
  * Gazebo with the arena generated from config/layout.yaml (world_gen.py)
  * the Team 8 Leo Rover (urdf/leo_mission_sim.urdf.xacro): lidar /scan, RGB-D camera,
    diff drive and the myCobot 280 Pi with gripper (arm:=auto: when mycobot_description is
    installed, otherwise a placeholder); robot_state_publisher; ros_gz bridges (Gazebo /odom
    is published as /wheel_odom_with_covariance, the LeoOS topic the navigation config uses)
  * leo_rover_navigation navigation.launch.py: laser filter, slam_toolbox, Nav2
  * leo_task_scheduler mission.launch.py: scheduler (bin survey, exploration, delivery),
    explore_lite + coverage gate, perception bridge, nav_logger, target_viz
  * SIMULATION-ONLY stand-ins: sim_detector (camera -> /perception/detections),
    sim_arm (/manipulate_object), sim_start (presses start once everything is ready)
  * RViz

Arena: config/layout.yaml (open, default) or obstacles:=true for config/layout_obstacles.yaml
(narrow gaps); any other file with layout:=<yaml>.
Arguments: layout:=<yaml>, obstacles:=false, rviz:=true, gz_gui:=true, auto_start:=true,
gazebo_markers:=true, explorer:=explore_lite|legacy, arm:=auto|true|false.
Use a separate ROS_DOMAIN_ID from the real robot.
"""
import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml

from leo_mission_sim.world_gen import build_world, load_layout

BRIDGED = [
    '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
    '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
    '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
    '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
    '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
    '/imu/data_raw@sensor_msgs/msg/Imu[gz.msgs.IMU',
    '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
    '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
    '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
    '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
]
# myCobot 280 Pi + adaptive gripper joint position commands (ROS 2 -> Gazebo), with arm:=true
ARM_BRIDGED = ['/arm/%s/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double' % joint
               for joint in ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6',
                             'gripper_left', 'gripper_right')]


def arm_share(context):
    """Share folder of mycobot_description if the arm model is used, else None."""
    arm = LaunchConfiguration('arm').perform(context)
    if arm == 'false':
        return None
    try:
        return get_package_share_directory('mycobot_description')
    except PackageNotFoundError:
        if arm == 'true':
            raise RuntimeError('arm:=true needs the mycobot_description package (team '
                               'repository); build and source it, or use arm:=false')
        return None


def setup(context):
    """Generate the world, then build every action (needs the resolved arguments)."""
    share = get_package_share_directory('leo_mission_sim')
    nav_share = get_package_share_directory('leo_rover_navigation')
    task_share = get_package_share_directory('leo_task_scheduler')
    layout_path = LaunchConfiguration('layout').perform(context)
    if not layout_path:
        name = ('layout_obstacles.yaml'
                if LaunchConfiguration('obstacles').perform(context) == 'true'
                else 'layout.yaml')
        layout_path = os.path.join(share, 'config', name)
    layout = load_layout(layout_path)
    world_path = '/tmp/leo_mission_sim_%s.sdf' % layout['world_name']
    with open(world_path, 'w') as f:
        f.write(build_world(layout))

    mycobot_share = arm_share(context)
    robot_description = xacro.process(
        os.path.join(share, 'urdf', 'leo_mission_sim.urdf.xacro'),
        mappings={'with_arm': 'true' if mycobot_share else 'false'})
    # package:// mesh URIs as file:// so that Gazebo Harmonic finds the .dae meshes
    robot_description = robot_description.replace(
        'package://leo_description',
        'file://' + get_package_share_directory('leo_description'))
    if mycobot_share:
        robot_description = robot_description.replace(
            'package://mycobot_description', 'file://' + mycobot_share)
    sim = {'use_sim_time': True}
    gz_args = ('-r ' if LaunchConfiguration('gz_gui').perform(context) == 'true'
               else '-r -s ') + world_path

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description}, sim])
    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'leo_rover',
                   '-x', '0', '-y', '0', '-z', '0.05', '-Y', '0'])
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='sim_bridge',
        output='log', arguments=BRIDGED + (ARM_BRIDGED if mycobot_share else []),
        remappings=[('/odom', '/wheel_odom_with_covariance')],
        parameters=[sim])

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'navigation.launch.py')),
        launch_arguments={'use_sim_time': 'true', 'autostart': 'true', 'slam': 'true',
                          'publish_lidar_tf': 'false', 'ekf': 'false'}.items())
    # Mission parameters of the perception bridge with the simulation-only changes of
    # sim.yaml (perception_bridge_overrides) merged in.
    params = os.path.join(share, 'config', 'sim.yaml')
    with open(os.path.join(task_share, 'config', 'perception_bridge.yaml')) as f:
        bridge_cfg = yaml.safe_load(f)
    with open(params) as f:
        overrides = yaml.safe_load(f)['perception_bridge_overrides']['ros__parameters']
    bridge_cfg['perception_bridge']['ros__parameters'].update(overrides)
    bridge_path = '/tmp/leo_mission_sim_perception_bridge.yaml'
    with open(bridge_path, 'w') as f:
        yaml.safe_dump(bridge_cfg, f)

    mission = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(task_share, 'launch', 'mission.launch.py')),
        launch_arguments={'use_sim_time': 'true',
                          'explorer': LaunchConfiguration('explorer'),
                          'bridge_params': bridge_path,
                          # target_viz also draws the targets in Gazebo (map = world here)
                          'gazebo_markers': LaunchConfiguration('gazebo_markers')}.items())

    detector = Node(package='leo_mission_sim', executable='sim_detector', output='screen',
                    parameters=[params, sim])
    arm = Node(package='leo_mission_sim', executable='sim_arm', output='screen',
               parameters=[params, {'layout': layout_path}, sim])
    starter = Node(package='leo_mission_sim', executable='sim_start', output='screen',
                   parameters=[params, sim],
                   condition=IfCondition(LaunchConfiguration('auto_start')))
    rviz = Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', os.path.join(share, 'rviz', 'sim_mission.rviz')],
                parameters=[sim], condition=IfCondition(LaunchConfiguration('rviz')))

    return [
        gazebo, state_publisher, spawn, bridge, rviz,
        # Navigation once the clock, TF and scan are coming; the mission after Nav2.
        TimerAction(period=5.0, actions=[navigation]),
        TimerAction(period=8.0, actions=[mission, detector, arm, starter]),
    ]


def generate_launch_description():
    """Declare the arguments; everything else is built in setup()."""
    return LaunchDescription([
        DeclareLaunchArgument('layout', default_value='',
                              description='Arena file; empty = config/layout.yaml, or '
                                          'layout_obstacles.yaml with obstacles:=true'),
        DeclareLaunchArgument('obstacles', default_value='false',
                              description='true: arena with narrow gaps and more obstacles'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gz_gui', default_value='true',
                              description='false: run Gazebo headless (server only)'),
        DeclareLaunchArgument('auto_start', default_value='true',
                              description='Call /task_scheduler/start once Nav2 and the '
                                          'arm are ready'),
        DeclareLaunchArgument('gazebo_markers', default_value='true',
                              description='Draw object_pose / approach_pose in Gazebo too '
                                          '(needs python3-gz-transport13)'),
        DeclareLaunchArgument('explorer', default_value='explore_lite',
                              choices=['explore_lite', 'legacy']),
        DeclareLaunchArgument('arm', default_value='auto', choices=['auto', 'true', 'false'],
                              description='myCobot model: auto = when mycobot_description '
                                          'is installed'),
        OpaqueFunction(function=setup),
    ])
