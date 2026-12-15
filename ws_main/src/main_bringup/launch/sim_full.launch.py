"""Top-level simulation entry point for the integrated Leo Rover + myCobot 280 Pi stack."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim_pkg = get_package_share_directory('leo_mission_sim')

    return LaunchDescription([
        DeclareLaunchArgument(
            'auto_start',
            default_value='true',
            description='Automatically start the mission once Nav2 and sensors are active',
        ),
        DeclareLaunchArgument(
            'obstacles',
            default_value='false',
            description='Load the obstacle course layout instead of the open arena',
        ),
        DeclareLaunchArgument(
            'gz_gui',
            default_value='true',
            description='Launch Gazebo with graphical interface',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Launch RViz2 visualization',
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(sim_pkg, 'launch', 'sim_mission.launch.py')
            ),
            launch_arguments={
                'auto_start': LaunchConfiguration('auto_start'),
                'obstacles': LaunchConfiguration('obstacles'),
                'gz_gui': LaunchConfiguration('gz_gui'),
                'rviz': LaunchConfiguration('rviz'),
            }.items(),
        ),
    ])