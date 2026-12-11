"""Reasoner and part selector of the bin-picking task."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('bin_picking_reasoning'), 'config', 'reasoning.yaml')
    return LaunchDescription([
        Node(package='bin_picking_reasoning', executable='reasoner_node', name='reasoner',
             parameters=[config], output='screen'),
        Node(package='bin_picking_reasoning', executable='part_selector_node', name='part_selector',
             parameters=[config], output='screen'),
    ])
