"""Exploration on its own on the real robot: SLAM + Nav2 + explore_lite, nothing else.

For testing mapping and frontier exploration without the rest of the mission. The task
scheduler, perception bridge, target_viz and arm interface are NOT started, so no block
is picked and the robot never returns to the start by itself.

Started here:
  * leo_rover_navigation navigation.launch.py: laser filter, slam_toolbox (slam:=true),
    Nav2 (all of its arguments are passed through, see below)
  * SLAM defaults to slam_toolbox's own mapper_params_online_async.yaml, unchanged, as in
    Omer's SLAM test on the real robot. Use this repo's tuned file with
    slam_params_file:=$(ros2 pkg prefix leo_rover_navigation)/share/leo_rover_navigation/config/slam_toolbox_params.yaml
  * explore_coverage (camera coverage gate) + explore_lite   explore:=true
  * nav_logger (direction changes -> ~/.ros/nav_log/*.csv)   nav_logger:=true
  * ros2 bag record                                          record_bag:=true

Start the Leo Rover drivers and the lidar driver first, as for the full mission.

The robot does NOT move until exploration is requested by hand (there is no scheduler):
  ros2 topic pub --once /explore/resume std_msgs/msg/Bool '{data: true}'    # start / resume
  ros2 topic pub --once /explore/resume std_msgs/msg/Bool '{data: false}'   # pause
When explore_lite has no frontier left, explore_coverage logs "Search exhausted"; the
robot then stays where it is (the scheduler that would send it home is not running).

explore:=false gives SLAM + Nav2 only (drive with teleop, or send goals from RViz).
"""
import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Same topic set as docs/verification.md, minus the mission-only topics.
BAG_TOPICS = [
    '/map', '/scan', '/scan_filtered', '/tf', '/tf_static', '/cmd_vel', '/plan',
    '/explore_coverage/status', '/explore/status', '/explore/frontiers',
    '/navigate_to_pose/_action/status',
]


def generate_launch_description():
    """Launch navigation.launch.py, the explore_lite pair, nav_logger and an optional rosbag."""
    sched_share = get_package_share_directory('leo_task_scheduler')
    nav_share = get_package_share_directory('leo_rover_navigation')
    # Same SLAM as Omer's real-robot test: slam_toolbox online async with its default
    # parameters (not this repo's config/slam_toolbox_params.yaml).
    slam_default = os.path.join(get_package_share_directory('slam_toolbox'),
                                'config', 'mapper_params_online_async.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    sim = {'use_sim_time': use_sim_time}
    explore = IfCondition(LaunchConfiguration('explore'))

    # Arguments forwarded unchanged to navigation.launch.py (same defaults as there).
    nav_args = {
        'use_sim_time': 'false',
        'autostart': 'false',
        'params_file': os.path.join(nav_share, 'config', 'nav2_params.yaml'),
        'slam': 'true',
        'slam_params_file': slam_default,
        'use_laser_filter': 'true',
        'publish_lidar_tf': 'false',
        'lidar_frame': 'laser',
        'lidar_x': '0.069',   # measured 9 Dec 2026, see navigation.launch.py
        'lidar_y': '0.0',
        'lidar_z': '0.032',
        'lidar_yaw': '0.0',
        'ekf': 'false',
    }

    args = [DeclareLaunchArgument(name, default_value=value,
                                  description='Passed to navigation.launch.py')
            for name, value in nav_args.items()]
    args += [
        DeclareLaunchArgument('explore', default_value='true',
                              description='Start explore_coverage + explore_lite'),
        DeclareLaunchArgument('explore_lite_params', default_value=os.path.join(
            sched_share, 'config', 'explore_lite.yaml')),
        DeclareLaunchArgument('explore_delay', default_value='5.0',
                              description='Seconds before the exploration nodes start'),
        DeclareLaunchArgument('nav_logger', default_value='true'),
        DeclareLaunchArgument('nav_logger_params', default_value=os.path.join(
            sched_share, 'config', 'nav_logger.yaml')),
        DeclareLaunchArgument('record_bag', default_value='false'),
        DeclareLaunchArgument('bag_dir', default_value=os.path.expanduser('~/bags'),
                              description='A time-stamped bag folder is created in here'),
    ]

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'navigation.launch.py')),
        launch_arguments={name: LaunchConfiguration(name) for name in nav_args}.items(),
    )

    exploration = TimerAction(period=LaunchConfiguration('explore_delay'), actions=[
        Node(package='leo_task_scheduler', executable='explore_coverage',
             name='explore_coverage', output='screen', condition=explore,
             parameters=[LaunchConfiguration('explore_lite_params'), sim]),
        Node(package='explore_lite', executable='explore', name='explore_node',
             output='screen', condition=explore,
             parameters=[LaunchConfiguration('explore_lite_params'), sim],
             remappings=[('explore/resume', '/explore_lite/resume')]),
    ])

    nav_logger = Node(package='leo_task_scheduler', executable='nav_logger',
                      name='nav_logger', output='screen',
                      condition=IfCondition(LaunchConfiguration('nav_logger')),
                      parameters=[LaunchConfiguration('nav_logger_params'), sim])

    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    bag = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-o',
             [LaunchConfiguration('bag_dir'), '/exploration_test_' + stamp]] + BAG_TOPICS,
        output='screen',
        condition=IfCondition(LaunchConfiguration('record_bag')),
    )

    return LaunchDescription(args + [navigation, exploration, nav_logger, bag])
