#!/usr/bin/env python3
#
# Modified for ROS2 Jazzy + Gazebo Harmonic
# Original Authors: Zhang Wanjie

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    launch_file_dir = os.path.join(get_package_share_directory('wpr_simulation2'), 'launch')
    pkg_share = get_package_share_directory('wpr_simulation2')

    world = os.path.join(
        pkg_share,
        'worlds',
        'wpb_simple.world'
    )

    # Set GZ_SIM_RESOURCE_PATH so Gazebo Harmonic can find mesh/model files
    # Point to parent of pkg_share so model://wpr_simulation2/... resolves correctly
    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.dirname(pkg_share)
    )

    # Launch Gazebo Harmonic using ros_gz_sim
    gz_sim_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-r ', world],
            'on_exit_shutdown': 'true',
        }.items()
    )

    spawn_robot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, 'spawn_wpb_lidar.launch.py')
        )
    )

    ld = LaunchDescription()

    ld.add_action(gz_resource_path)
    ld.add_action(gz_sim_cmd)
    ld.add_action(spawn_robot_cmd)

    return ld
