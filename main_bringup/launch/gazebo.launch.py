import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_main = get_package_share_directory('main_bringup')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_mycobot_desc = get_package_share_directory('mycobot_description')
    pkg_leo_desc = get_package_share_directory('leo_description')

    xacro_file = os.path.join(pkg_main, 'urdf', 'leo_mycobot.urdf.xacro')

    # Proses xacro menjadi XML string & ubah package:// langsung ke file:// absolut
    doc = xacro.process_file(xacro_file)
    robot_desc_xml = doc.toxml()
    robot_desc_xml = robot_desc_xml.replace(
        'package://mycobot_description', f'file://{pkg_mycobot_desc}'
    ).replace(
        'package://leo_description', f'file://{pkg_leo_desc}'
    )

    # 1. Robot State Publisher
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc_xml,
            'use_sim_time': True
        }]
    )

    # 2. Launch Gazebo Sim
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-r empty.sdf'}.items()
    )

    # 3. Spawn Robot ke Gazebo Sim
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'leo_mycobot', '-z', '0.2'],
        output='screen'
    )

    # 4. Bridge Topik ROS 2 <-> Gazebo Sim
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.PoseV',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/arm/joint1/cmd_pos@std_msgs/msg/Float64@gz.msgs.Double',
            '/arm/joint2/cmd_pos@std_msgs/msg/Float64@gz.msgs.Double',
            '/arm/joint3/cmd_pos@std_msgs/msg/Float64@gz.msgs.Double',
            '/arm/joint4/cmd_pos@std_msgs/msg/Float64@gz.msgs.Double',
            '/arm/joint5/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
            '/arm/joint6/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
            '/arm/gripper_left/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
            '/arm/gripper_right/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
        ],
        output='screen'
    )

    # 5. RViz2
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        node_robot_state_publisher,
        gazebo,
        spawn_entity,
        bridge,
        rviz2
    ])