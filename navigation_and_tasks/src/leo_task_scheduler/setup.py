from glob import glob
from setuptools import setup

setup(
    name='leo_task_scheduler',
    version='0.1.0',
    packages=['leo_task_scheduler'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/leo_task_scheduler']),
        ('share/leo_task_scheduler', ['package.xml']),
        ('share/leo_task_scheduler/config', glob('config/*.yaml')),
        ('share/leo_task_scheduler/launch', glob('launch/*.launch.py')),
        ('share/leo_task_scheduler/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shine574269',
    maintainer_email='1315572180@qq.com',
    description='Object retrieval mission scheduler for ROS 2 Jazzy',
    license='TODO',
    entry_points={'console_scripts': [
        'scheduler = leo_task_scheduler.node:main',
        'dry_run = leo_task_scheduler.dry_run:main',
        'frontier_explorer = leo_task_scheduler.explorer_node:main',
        'explore_coverage = leo_task_scheduler.coverage_gate_node:main',
        'nav_logger = leo_task_scheduler.nav_logger_node:main',
        'mock_world = leo_task_scheduler.mock_world:main',
        'perception_bridge = leo_task_scheduler.perception_bridge:main',
        'target_viz = leo_task_scheduler.target_viz_node:main',
    ]},
)
