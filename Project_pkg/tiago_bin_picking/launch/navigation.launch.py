"""Nav2 with slam_toolbox for the TIAGo public simulation, with the parameters of this package."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    config = os.path.join(get_package_share_directory('tiago_bin_picking'), 'config')
    nav2_launch = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')
    params_file = RewrittenYaml(
        source_file=os.path.join(config, 'nav2_params.yaml'),
        param_rewrites={'default_nav_to_pose_bt_xml': os.path.join(config, 'nav2_navigate_to_pose.xml')},
        convert_types=True)
    common = {'params_file': params_file, 'use_sim_time': LaunchConfiguration('use_sim_time')}.items()

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='True'),
        DeclareLaunchArgument('slam', default_value='True', description='Build the map with slam_toolbox'),
        DeclareLaunchArgument('rviz', default_value='False'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2_launch, 'navigation_launch.py')),
                                 launch_arguments=common),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2_launch, 'slam_launch.py')),
                                 launch_arguments=common, condition=IfCondition(LaunchConfiguration('slam'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2_launch, 'rviz_launch.py')),
                                 condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
