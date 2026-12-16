"""Launches ws_detection (object_detection) together with ws_main (mission_sequencer)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    use_sim = LaunchConfiguration('use_sim').perform(context).lower() == 'true'

    # Remap camera topics when testing against Gazebo simulation instead of physical RealSense
    camera_remappings = []
    if use_sim:
        camera_remappings = [
            ('/camera/camera/color/image_raw', '/camera/image'),
            ('/camera/camera/aligned_depth_to_color/image_raw', '/camera/depth_image'),
            ('/camera/camera/color/camera_info', '/camera/camera_info'),
        ]

    detector_node = Node(
        package='object_detection',
        executable='colour',
        name='colour_detector',
        output='screen',
        parameters=[{'use_sim_time': use_sim}],
        remappings=camera_remappings,
    )

    sequencer_node = Node(
        package='main_bringup',
        executable='mission_sequencer',
        name='mission_sequencer',
        output='screen',
        parameters=[{'use_sim_time': use_sim}],
    )

    return [detector_node, sequencer_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim',
            default_value='false',
            description='Remap RealSense topics to Gazebo simulation camera topics',
        ),
        OpaqueFunction(function=launch_setup),
    ])