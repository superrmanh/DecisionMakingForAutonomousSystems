"""Manipulation skills, with the Gazebo grasp helper in simulation."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    world_frame = LaunchConfiguration('world_frame')
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('world_frame', default_value='map'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('sim_grasp', default_value='true',
                              description='Attach grasped parts to the wrist in Gazebo'),
        Node(package='bin_picking_manipulation', executable='manipulation_node', name='manipulation',
             parameters=[{'world_frame': world_frame, 'use_sim_time': use_sim_time}], output='screen'),
        Node(package='bin_picking_manipulation', executable='sim_grasp_node', name='sim_grasp',
             parameters=[{'use_sim_time': use_sim_time}], output='screen',
             condition=IfCondition(LaunchConfiguration('sim_grasp'))),
    ])
