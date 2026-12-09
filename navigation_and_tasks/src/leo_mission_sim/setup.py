from glob import glob
from setuptools import setup

setup(
    name='leo_mission_sim',
    version='0.1.0',
    packages=['leo_mission_sim'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/leo_mission_sim']),
        ('share/leo_mission_sim', ['package.xml']),
        ('share/leo_mission_sim/launch', glob('launch/*.launch.py')),
        ('share/leo_mission_sim/config', glob('config/*.yaml')),
        ('share/leo_mission_sim/urdf', glob('urdf/*.xacro')),
        ('share/leo_mission_sim/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shine574269',
    maintainer_email='1315572180@qq.com',
    description='Gazebo Sim mission test for the Team 8 Leo Rover navigation and task stack',
    license='TODO',
    entry_points={'console_scripts': [
        'sim_detector = leo_mission_sim.sim_detector_node:main',
        'sim_arm = leo_mission_sim.sim_arm_node:main',
        'sim_start = leo_mission_sim.sim_start_node:main',
        'world_gen = leo_mission_sim.world_gen:main',
    ]},
)
