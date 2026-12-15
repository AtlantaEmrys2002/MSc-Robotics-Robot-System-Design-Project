"""Mission nodes on the real robot: task scheduler, explorer, perception bridge.

Start the robot drivers, lidar, SLAM and Nav2 first (leo_rover_navigation
navigation.launch.py). The scheduler stays in IDLE until
`ros2 service call /task_scheduler/start std_srvs/srv/Trigger '{}'` (C7, RQ5.1).

explorer:=explore_lite (default): explore_lite (m-explore-ros2, src/third_party) driven
by the camera-coverage gate (config/explore_lite.yaml).
explorer:=legacy: the older Python frontier explorer (config/explorer.yaml).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Launch the task scheduler, exploration (explore_lite + coverage gate, or the legacy explorer), nav_logger and perception bridge."""
    share = get_package_share_directory('leo_task_scheduler')
    use_sim_time = LaunchConfiguration('use_sim_time')
    sim = {'use_sim_time': use_sim_time}
    lite = LaunchConfigurationEquals('explorer', 'explore_lite')
    legacy = LaunchConfigurationEquals('explorer', 'legacy')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('explorer', default_value='explore_lite',
                              choices=['explore_lite', 'legacy']),
        DeclareLaunchArgument('scheduler_params', default_value=os.path.join(
            share, 'config', 'scheduler.example.yaml')),
        DeclareLaunchArgument('explore_lite_params', default_value=os.path.join(
            share, 'config', 'explore_lite.yaml')),
        DeclareLaunchArgument('explorer_params', default_value=os.path.join(
            share, 'config', 'explorer.yaml')),
        DeclareLaunchArgument('bridge_params', default_value=os.path.join(
            share, 'config', 'perception_bridge.yaml')),
        DeclareLaunchArgument('nav_logger_params', default_value=os.path.join(
            share, 'config', 'nav_logger.yaml')),
        DeclareLaunchArgument('target_viz_params', default_value=os.path.join(
            share, 'config', 'target_viz.yaml')),
        DeclareLaunchArgument('gazebo_markers', default_value='false',
                              description='Also draw the targets in Gazebo Sim'),
        Node(package='leo_task_scheduler', executable='scheduler', name='task_scheduler',
             output='screen',
             parameters=[LaunchConfiguration('scheduler_params'), sim]),
        Node(package='leo_task_scheduler', executable='explore_coverage',
             name='explore_coverage', output='screen', condition=lite,
             parameters=[LaunchConfiguration('explore_lite_params'), sim]),
        Node(package='explore_lite', executable='explore', name='explore_node',
             output='screen', condition=lite,
             parameters=[LaunchConfiguration('explore_lite_params'), sim],
             remappings=[('explore/resume', '/explore_lite/resume')]),
        Node(package='leo_task_scheduler', executable='frontier_explorer',
             name='frontier_explorer', output='screen', condition=legacy,
             parameters=[LaunchConfiguration('explorer_params'), sim]),
        # Prints target and current position whenever the robot changes direction
        # (hardware team), and writes them to ~/.ros/nav_log/*.csv.
        Node(package='leo_task_scheduler', executable='nav_logger', name='nav_logger',
             output='screen', parameters=[LaunchConfiguration('nav_logger_params'), sim]),
        # Table / CSV / RViz (and optional Gazebo) markers of object_pose and approach_pose.
        Node(package='leo_task_scheduler', executable='target_viz', name='target_viz',
             output='screen',
             parameters=[LaunchConfiguration('target_viz_params'), sim,
                         {'gazebo_markers': LaunchConfiguration('gazebo_markers')}]),
        Node(package='leo_task_scheduler', executable='perception_bridge',
             name='perception_bridge', output='screen',
             parameters=[LaunchConfiguration('bridge_params'), sim]),
    ])
