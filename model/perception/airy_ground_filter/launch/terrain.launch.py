"""Downstream only. Start the Aether driver and Sensor Kit separately."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    pkg = 'airy_ground_filter'
    config = str(Path(get_package_share_directory(pkg)) / 'config' / 'aether.yaml')
    sim = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    source = {'input_mode': LaunchConfiguration('input_mode')}
    return LaunchDescription([
        DeclareLaunchArgument('input_mode', default_value='filtered', choices=['raw', 'filtered']),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package=pkg, executable='airy_align', parameters=[config, sim, source]),
        Node(package=pkg, executable='airy_segment', parameters=[config, sim]),
    ])
