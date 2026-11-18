import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    package_name = 'gui_controller_leo'

    config_file = os.path.join(
        get_package_share_directory(package_name),
        'config',
        'gui_controller.yaml'
    )

    gui_controller = Node(
        package=package_name,
        executable='gui_controller',
        name='gui_controller',
        output='screen',
        parameters=[config_file]
    )

    return LaunchDescription([
        gui_controller
    ])
