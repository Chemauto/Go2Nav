#!/usr/bin/env python3
#
# Modified for ROS2 Jazzy + Gazebo Harmonic
# Original Authors: Zhang Wanjie

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    launch_file_dir = os.path.join(get_package_share_directory('wpr_simulation2'), 'launch')
    pkg_share = get_package_share_directory('wpr_simulation2')
    pose_x = LaunchConfiguration('pose_x')
    pose_y = LaunchConfiguration('pose_y')
    pose_theta = LaunchConfiguration('pose_theta')

    world = os.path.join(
        pkg_share,
        'worlds',
        'robocup_home.world'
    )

    # Set GZ_SIM_RESOURCE_PATH so Gazebo Harmonic can find mesh/model files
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
        ),
        launch_arguments={
            'pose_x': pose_x,
            'pose_y': pose_y,
            'pose_theta': pose_theta,
        }.items()
    )

    spawn_objects = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, 'spawn_objects.launch.py')
        )
    )

    ld = LaunchDescription()

    ld.add_action(DeclareLaunchArgument('pose_x', default_value='-4.7'))
    ld.add_action(DeclareLaunchArgument('pose_y', default_value='-0.5'))
    ld.add_action(DeclareLaunchArgument('pose_theta', default_value='0.0'))
    ld.add_action(gz_resource_path)
    ld.add_action(gz_sim_cmd)
    ld.add_action(spawn_robot_cmd)
    ld.add_action(spawn_objects)

    return ld
