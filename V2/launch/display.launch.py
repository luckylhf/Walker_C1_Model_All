"""ROS 2 RViz display with selectable standalone URDF and legal knee initialization."""
import json
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    share = Path(get_package_share_directory('walker_c1_description'))
    variant = LaunchConfiguration('variant').perform(context)
    variants = {
        'no_hands': 'walker_c1',
        'with_Uhands': 'walker_c1_with_Uhands',
        'with_hands': 'walker_c1_with_Uhands',
        'with_dummyhands': 'walker_c1_with_dummyhands',
        'with_dh116s': 'walker_c1_with_dh116s',
    }
    if variant not in variants:
        raise ValueError(f'variant must be one of {", ".join(variants)}')
    stem = variants[variant]
    description = (share / 'urdf' / f'{stem}.urdf').read_text()
    config = json.loads((share / 'config' / f'{stem}_joints.json').read_text())
    zeros = {
        f'zeros.{name}': config['home'][name]
        for name in ('L_knee_pitch_joint', 'R_knee_pitch_joint', *config.get('hand_command_ranges_rad', {}))
    }
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             parameters=[zeros], condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             parameters=[zeros], condition=UnlessCondition(LaunchConfiguration('gui'))),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'config/display.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('variant', default_value='no_hands'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        OpaqueFunction(function=setup),
    ])
