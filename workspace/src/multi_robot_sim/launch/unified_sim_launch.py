#!/usr/bin/env python3
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction, GroupAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _inject_scenario_arg(context, *args, **kwargs):
    # view_hospital.launch.py -> hospital.launch.py and
    # smrta_multi_robot_launch.py parse the scenario file from sys.argv
    # ('input_file:=...'), NOT from declared launch arguments. Since all
    # includes run inside this same launch process, appending to sys.argv
    # here (before any TimerAction fires) makes both of them see it.
    input_file = context.launch_configurations.get('input_file')
    already_set = any(a.startswith('input_file:=') for a in sys.argv)
    if input_file and not already_set:
        if not os.path.isfile(input_file):
            raise RuntimeError(
                f"[unified_sim_launch] Scenario file not found: {input_file}")
        sys.argv.append(f'input_file:={input_file}')
        print(f"[unified_sim_launch] Injected scenario file: {input_file}")
    return []


def generate_launch_description():
    sim_dir = get_package_share_directory('multi_robot_sim')
    hospital_dir = get_package_share_directory('aws_robomaker_hospital_world')
    costmap_dir = get_package_share_directory('multi_robot_costmap_plugin')

    # --- Stage 1 (t=0): Gazebo world + robot spawning ---
    gazebo_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(hospital_dir, 'launch', 'view_hospital.launch.py')))

    # --- Stage 2 (t=nav_delay): nav stack, map server, SMrTA wrappers, RViz ---
    smrta_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_dir, 'launch', 'test_multi_robot_launch.py',)))

    # --- Stage 3 (t=costmap_delay): global costmap fusion ---
    costmap_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(costmap_dir, 'launch', 'multi_robot_costmap_launch.py')))


    gazebo_group = GroupAction(
    scoped=True, forwarding=False,
    launch_configurations={'headless': LaunchConfiguration('headless')},
    actions=[gazebo_include])

    smrta_group = GroupAction(
        scoped=True, forwarding=False,
        launch_configurations={'use_rviz': LaunchConfiguration('use_rviz')},
        actions=[smrta_include])


    return LaunchDescription([
        DeclareLaunchArgument(
            'input_file',
            default_value=os.path.join(sim_dir, 'config', 'robot_setup_6.json'),
            description='Scenario JSON with robot start positions'),
        DeclareLaunchArgument(
            'nav_delay',
            default_value='10.0',
            description='Seconds to wait after Gazebo before starting the nav/SMrTA stack'),
        # DeclareLaunchArgument(
        #     'costmap_delay',
        #     default_value='30.0',
        #     description='Seconds to wait after Gazebo before starting costmap fusion'),
        DeclareLaunchArgument(
            'headless', default_value='False', description='Run Gazebo without its GUI'),
        DeclareLaunchArgument(
            'use_rviz', default_value='True', description='Whether to start RViz'),
        # Must run BEFORE the includes so sys.argv is populated first
        OpaqueFunction(function=_inject_scenario_arg),
        gazebo_group,
        TimerAction(period=LaunchConfiguration('nav_delay'),
                    actions=[smrta_group]),
        # TimerAction(period=LaunchConfiguration('costmap_delay'),
        #             actions=[costmap_include]),
    ])
