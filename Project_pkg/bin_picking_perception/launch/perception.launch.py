"""Bin inspector of the bin-picking task."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world_frame', default_value='map'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='bin_picking_perception', executable='bin_inspector_node', name='bin_inspector',
             parameters=[{'world_frame': LaunchConfiguration('world_frame'),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}],
             output='screen'),
    ])
