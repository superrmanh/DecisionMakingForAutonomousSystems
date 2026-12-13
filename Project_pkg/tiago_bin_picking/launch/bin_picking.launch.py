"""Complete bin-picking system in simulation.

Starts the TIAGo simulation with the bin-picking world (Gazebo, Nav2 with SLAM and MoveIt), the
knowledge base, the reasoning, perception and manipulation nodes and the behaviour tree
executor. The task starts when the tree is requested from the executor:

    ros2 action send_goal /behaviour_tree_server btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: BinPicking}"

or at once with start_tree:=true.

Viewers: RViz with the plans of the base and the arm and the detected parts (rviz:=true) and the
monitor window with the behaviour tree and the part selection (monitor:=true).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def include(package, launch_file, arguments):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    source = (PythonLaunchDescriptionSource(path) if launch_file.endswith('.py')
              else AnyLaunchDescriptionSource(path))
    return IncludeLaunchDescription(source, launch_arguments=arguments.items())


def generate_launch_description():
    kb_db_name = LaunchConfiguration('kb_db_name')
    # Bins and parts are located in odom, the frame of the object frames published by the tree (it does not
    # jump when SLAM corrects the map while the robot works at a bin)
    sim_time = {'use_sim_time': 'true', 'world_frame': 'odom'}

    simulation = include('tiago_bin_picking', 'tiago_gazebo.launch.py', {
        'base_type': LaunchConfiguration('base_type'),
        'is_public_sim': 'True',
        'world_name': 'bin_picking_world',
        'navigation': 'True',
        'slam': 'True',
        'moveit': 'True',
        'tuck_arm': 'True',
        'gzclient': LaunchConfiguration('gzclient'),
        'rviz': 'False',
    })

    # Parts dropped at random poses into the source bin
    parts = Node(package='tiago_bin_picking', executable='spawn_parts.py', name='part_spawner', output='screen',
                 parameters=[{'part_count': ParameterValue(LaunchConfiguration('part_count'), value_type=int),
                              'seed': ParameterValue(LaunchConfiguration('part_seed'), value_type=int)}])

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        arguments=['-d', os.path.join(get_package_share_directory('tiago_bin_picking'), 'config', 'bin_picking.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')))
    monitor = Node(package='tiago_bin_picking', executable='bt_viewer.py', name='bt_viewer', output='log',
                   condition=IfCondition(LaunchConfiguration('monitor')))

    # Knowledge base, emptied first so that nothing is left from a previous run
    knowledge_base = Node(
        package='kb_interface', executable='kb_interface_node', name='kb_interface', namespace='kb',
        parameters=[{'kb_db_name': kb_db_name,
                     'get_fluent_assertions_srv_name': 'get_fluent_assertions',
                     'update_kb_srv_name': 'update_kb'}],
        output='screen')
    reset_kb = ExecuteProcess(
        cmd=['mongosh', '--quiet', '--eval', ['db.getSiblingDB("', kb_db_name, '").dropDatabase()']],
        output='screen', condition=IfCondition(LaunchConfiguration('reset_kb')))
    start_kb_after_reset = RegisterEventHandler(
        OnProcessExit(target_action=reset_kb, on_exit=[knowledge_base]),
        condition=IfCondition(LaunchConfiguration('reset_kb')))
    start_kb = TimerAction(period=0.0, actions=[knowledge_base],
                           condition=UnlessCondition(LaunchConfiguration('reset_kb')))

    # Task nodes, once the simulation clock and the robot are up
    task_nodes = TimerAction(period=LaunchConfiguration('task_delay'), actions=[
        include('bin_picking_reasoning', 'reasoning.launch.py', {}),
        include('bin_picking_perception', 'perception.launch.py', sim_time),
        include('bin_picking_manipulation', 'manipulation.launch.py', {**sim_time, 'sim_grasp': 'true'}),
        include('tiago_bin_picking', 'tree_executor.launch.xml', {'base_type': LaunchConfiguration('base_type')}),
    ])

    start_tree = TimerAction(
        period=LaunchConfiguration('tree_delay'),
        condition=IfCondition(LaunchConfiguration('start_tree')),
        actions=[ExecuteProcess(
            cmd=['ros2', 'action', 'send_goal', '/behaviour_tree_server',
                 'btcpp_ros2_interfaces/action/ExecuteTree', '{target_tree: BinPicking}'],
            output='screen')])

    return LaunchDescription([
        DeclareLaunchArgument('base_type', default_value='omni_base', choices=['omni_base', 'pmb2']),
        DeclareLaunchArgument('gzclient', default_value='True', description='Show the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='True',
                              description='Show RViz with the plans of the base and the arm and the detected parts'),
        DeclareLaunchArgument('monitor', default_value='True',
                              description='Show the behaviour tree and part selection monitor'),
        DeclareLaunchArgument('part_count', default_value='7',
                              description='Number of parts dropped into the source bin'),
        DeclareLaunchArgument('part_seed', default_value='-1',
                              description='Seed of the random part poses (negative: different in every run)'),
        DeclareLaunchArgument('kb_db_name', default_value='bin_picking_store',
                              description='MongoDB database of the knowledge base'),
        DeclareLaunchArgument('reset_kb', default_value='true',
                              description='Empty the knowledge base before starting'),
        DeclareLaunchArgument('task_delay', default_value='25.0',
                              description='Seconds between the simulation start and the task nodes'),
        DeclareLaunchArgument('start_tree', default_value='false',
                              description='Start the BinPicking tree automatically'),
        DeclareLaunchArgument('tree_delay', default_value='60.0',
                              description='Seconds before the tree is started (start_tree:=true)'),
        simulation,
        parts,
        reset_kb,
        start_kb_after_reset,
        start_kb,
        task_nodes,
        start_tree,
        rviz,
        monitor,
    ])
