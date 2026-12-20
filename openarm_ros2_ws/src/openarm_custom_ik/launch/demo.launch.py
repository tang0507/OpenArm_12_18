from pathlib import Path
import sys
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = 'openarm_custom_ik'
    config = Path(get_package_share_directory(pkg))/'config'
    sys.path.insert(0, str(Path(get_package_prefix(pkg))/'lib'/pkg))
    from model import mock_robot, exclusive_demo
    global demo_lock
    demo_lock = exclusive_demo()
    robot, limits = mock_robot()
    description = ParameterValue(ET.tostring(robot, encoding='unicode'), value_type=str)
    ns = 'openarm_demo'
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=ns, parameters=[{'robot_description': description, 'publish_frequency': 50.0}]),
        Node(package='controller_manager', executable='ros2_control_node',
             namespace=ns, parameters=[{'robot_description': description}, str(config/'mock.yaml')],
             remappings=[('/joint_states', '/openarm_demo/joint_states')],
             on_exit=Shutdown(reason='Mock controller stopped')),
        Node(package='controller_manager', executable='spawner', namespace=ns,
             arguments=['joint_state_broadcaster', 'right_joint_trajectory_controller',
                        '-c', '/openarm_demo/controller_manager'], output='screen'),
        Node(package=pkg, executable='ik_node.py', namespace=ns, output='screen',
             parameters=[{'limits': limits.flatten().tolist()}],
             on_exit=Shutdown(reason='IK node stopped')),
        Node(package='rviz2', executable='rviz2', name='openarm_ik_view',
             arguments=['-d', str(config/'openarm.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz')),
             on_exit=Shutdown(reason='RViz closed')),
    ])
