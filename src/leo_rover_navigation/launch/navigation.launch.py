"""Nav2 on a live SLAM map for the Team 8 Leo Rover (ROS 2 Jazzy).

No map is loaded beforehand (RQ4.1): slam_toolbox builds /map and publishes map -> odom
while Nav2 plans and drives on it. This file does NOT start the Leo Rover drivers, the
lidar driver, robot_state_publisher or RViz, and it sends no goals.

Started here (each can be switched off):
  * laser_filters chain   /scan -> /scan_filtered        use_laser_filter:=true
  * slam_toolbox          online async mapping           slam:=true
  * static TF base_link -> laser (until the URDF has it)  publish_lidar_tf:=false
  * Nav2 navigation stack (navigation_launch.py, no AMCL / map_server)

Team agreement: during development each member may run their own SLAM (slam:=true, the
default). For integration and the final demo, Omer starts slam_toolbox and navigation is
launched with slam:=false, so that only one node publishes map -> odom.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Launch laser filter, optional slam_toolbox, optional lidar TF and the Nav2 stack (no prior map, RQ4.1)."""
    share = get_package_share_directory('leo_rover_navigation')
    nav2_launch = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
    slam_launch = os.path.join(
        get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')

    use_sim_time = LaunchConfiguration('use_sim_time')

    args = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'autostart', default_value='false',
            description='Activate Nav2 immediately. Keep false until TF, scan, odometry '
                        'and footprint have been checked; then use the RViz Nav2 panel '
                        'Startup button or relaunch with autostart:=true'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(share, 'config', 'nav2_params.yaml'),
            description='Nav2 parameters'),
        DeclareLaunchArgument(
            'slam', default_value='true',
            description='Start slam_toolbox here (false if SLAM is launched separately)'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(share, 'config', 'slam_toolbox_params.yaml'),
            description='slam_toolbox parameters (only used when slam:=true)'),
        DeclareLaunchArgument(
            'use_laser_filter', default_value='true',
            description='Remove hits on the robot itself: /scan -> /scan_filtered'),
        DeclareLaunchArgument(
            'laser_filter_params',
            default_value=os.path.join(share, 'config', 'laser_filter.yaml')),
        DeclareLaunchArgument(
            'publish_lidar_tf', default_value='false',
            description='Publish a static base_link -> lidar_frame transform from the '
                        'lidar_* arguments. Only until the robot URDF includes the lidar'),
        DeclareLaunchArgument('lidar_frame', default_value='laser',
                              description='frame_id of the rplidar_ros driver'),
        DeclareLaunchArgument('lidar_x', default_value='0.0', description='MEASURE [m]'),
        DeclareLaunchArgument('lidar_y', default_value='0.0', description='MEASURE [m]'),
        DeclareLaunchArgument('lidar_z', default_value='0.2', description='MEASURE [m]'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0', description='MEASURE [rad]'),
    ]

    laser_filter = Node(
        package='laser_filters',
        executable='scan_to_scan_filter_chain',
        name='scan_to_scan_filter_chain',
        parameters=[LaunchConfiguration('laser_filter_params'),
                    {'use_sim_time': use_sim_time}],
        remappings=[('scan', '/scan'), ('scan_filtered', '/scan_filtered')],
        condition=IfCondition(LaunchConfiguration('use_laser_filter')),
    )

    lidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lidar_static_tf',
        arguments=[
            '--x', LaunchConfiguration('lidar_x'),
            '--y', LaunchConfiguration('lidar_y'),
            '--z', LaunchConfiguration('lidar_z'),
            '--yaw', LaunchConfiguration('lidar_yaw'),
            '--frame-id', 'base_link',
            '--child-frame-id', LaunchConfiguration('lidar_frame'),
        ],
        condition=IfCondition(LaunchConfiguration('publish_lidar_tf')),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_launch),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': LaunchConfiguration('slam_params_file'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('slam')),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': LaunchConfiguration('params_file'),
            'autostart': LaunchConfiguration('autostart'),
            'use_composition': 'False',
        }.items(),
    )

    return LaunchDescription(args + [laser_filter, lidar_tf, slam, nav2])
