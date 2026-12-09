"""Whole mission against a MOCK world: real scheduler, explorer and perception bridge.

No robot, Gazebo, SLAM or Nav2 needed. NEVER run in the same ROS domain as a real robot:
    export ROS_DOMAIN_ID=77
    ros2 launch leo_task_scheduler mock_mission.launch.py rviz:=true
    ros2 service call /task_scheduler/start std_srvs/srv/Trigger '{}'
    ros2 topic echo /task_scheduler/status

explorer:=explore_lite (default) runs explore_lite (m-explore-ros2, src/third_party)
behind the camera-coverage gate; explorer:=legacy runs the older Python explorer.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Launch the mission nodes together with the mock world for a robot-free end-to-end test."""
    share = get_package_share_directory('leo_task_scheduler')
    params = os.path.join(share, 'config', 'mock_mission.yaml')
    lite = LaunchConfigurationEquals('explorer', 'explore_lite')
    legacy = LaunchConfigurationEquals('explorer', 'legacy')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Open RViz with map, coverage and mock objects'),
        DeclareLaunchArgument('explorer', default_value='explore_lite',
                              choices=['explore_lite', 'legacy']),
        DeclareLaunchArgument('layout', default_value='square',
                              choices=['square', 'l_shape', 'irregular'],
                              description='Shape of the mock arena (unknown to the robot)'),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'rviz', 'mock_mission.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='leo_task_scheduler', executable='mock_world', name='mock_world',
             output='screen', parameters=[params, {'layout': LaunchConfiguration('layout')}]),
        Node(package='leo_task_scheduler', executable='scheduler', name='task_scheduler',
             output='screen', parameters=[params]),
        Node(package='leo_task_scheduler', executable='explore_coverage',
             name='explore_coverage', output='screen', parameters=[params], condition=lite),
        Node(package='explore_lite', executable='explore', name='explore_node',
             output='screen', parameters=[params], condition=lite,
             remappings=[('explore/resume', '/explore_lite/resume')]),
        Node(package='leo_task_scheduler', executable='frontier_explorer',
             name='frontier_explorer', output='screen', parameters=[params],
             condition=legacy),
        # Prints target and current position whenever the robot changes direction
        # (hardware team), and writes them to ~/.ros/nav_log/*.csv.
        Node(package='leo_task_scheduler', executable='nav_logger', name='nav_logger',
             output='screen', parameters=[params]),
        # Table / CSV / RViz markers of every object_pose and approach_pose (target_viz).
        Node(package='leo_task_scheduler', executable='target_viz', name='target_viz',
             output='screen', parameters=[params]),
        Node(package='leo_task_scheduler', executable='perception_bridge',
             name='perception_bridge', output='screen', parameters=[params]),
    ])
