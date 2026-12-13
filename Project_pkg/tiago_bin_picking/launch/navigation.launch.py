"""Configure Nav2 and slam_toolbox for the selected TIAGo base in public simulation."""
import os
import tempfile
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('base_type', default_value='pmb2', choices=['pmb2', 'omni_base']),
        DeclareLaunchArgument('use_sim_time', default_value='True'),
        DeclareLaunchArgument('slam', default_value='True', description='Build the map with slam_toolbox'),
        DeclareLaunchArgument('rviz', default_value='False'),
        OpaqueFunction(function=launch_navigation),
    ])


def launch_navigation(context):
    config = os.path.join(get_package_share_directory('tiago_bin_picking'), 'config')
    nav2_launch = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')
    source = os.path.join(config, 'nav2_params.yaml')
    omni = LaunchConfiguration('base_type').perform(context) == 'omni_base'
    if omni:
        # PAL's rectangular footprint and front/rear scan layers, with lateral DWB sampling enabled.
        source = os.path.join(get_package_share_directory('omni_base_2dnav'), 'config', 'nav_public_sim.yaml')
    with open(source) as stream:
        params = yaml.safe_load(stream)
    params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = os.path.join(
        config, 'nav2_navigate_to_pose.xml')
    if omni:
        controller = params['controller_server']['ros__parameters']
        controller['min_y_velocity_threshold'] = 0.001
        controller['FollowPath'].update(min_vel_y=-0.25, max_vel_y=0.25, acc_lim_y=1.0,
                                        decel_lim_y=-1.0, vy_samples=5)
        params['velocity_smoother']['ros__parameters'].update(
            max_velocity=[1.0, 0.25, 1.0], min_velocity=[-0.5, -0.25, -1.0],
            max_accel=[2.5, 1.0, 3.2], max_decel=[-2.5, -1.0, -3.2])
    with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False) as stream:
        yaml.safe_dump(params, stream, sort_keys=False)
        params_file = stream.name
    common = {'params_file': params_file, 'use_sim_time': LaunchConfiguration('use_sim_time')}.items()

    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2_launch, 'navigation_launch.py')),
                                 launch_arguments=common),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2_launch, 'slam_launch.py')),
                                 launch_arguments=common, condition=IfCondition(LaunchConfiguration('slam'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2_launch, 'rviz_launch.py')),
                                 condition=IfCondition(LaunchConfiguration('rviz'))),
        RegisterEventHandler(OnShutdown(
            on_shutdown=lambda event, context: Path(params_file).unlink(missing_ok=True))),
    ]
