from setuptools import setup

setup(
    name='leo_nav_tests',
    version='0.1.0',
    packages=['leo_nav_tests'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/leo_nav_tests']),
        ('share/leo_nav_tests', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shine574269',
    maintainer_email='1315572180@qq.com',
    description='Real-robot test scripts for navigation, exploration and the mission',
    license='TODO',
    entry_points={'console_scripts': [
        'preflight = leo_nav_tests.preflight:main',
        'goal_test = leo_nav_tests.goal_test:main',
        'recovery_test = leo_nav_tests.recovery_test:main',
        'explore_test = leo_nav_tests.explore_test:main',
        'mission_test = leo_nav_tests.mission_test:main',
    ]},
)
