#!/usr/bin/env python3
#
# Modified for ROS2 Jazzy + Gazebo Harmonic
# Original Authors: Zhang Wanjie

import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    urdf_path = os.path.join(
        get_package_share_directory('wpr_simulation2'),
        'urdf',
        'nav_diff_base.urdf.xacro',
    )
    robot_description = xacro.process_file(urdf_path).toxml()

    robot_state_publisher_cmd = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    pose_x_arg = DeclareLaunchArgument('pose_x', default_value='0.0')
    pose_y_arg = DeclareLaunchArgument('pose_y', default_value='0.0')
    pose_theta_arg = DeclareLaunchArgument('pose_theta', default_value='0.0')

    pose_x = LaunchConfiguration('pose_x')
    pose_y = LaunchConfiguration('pose_y')
    pose_theta = LaunchConfiguration('pose_theta')

    spawn_robot_cmd = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'wpb_home',
            '-x', pose_x,
            '-y', pose_y,
            '-Y', pose_theta,
        ],
        output='screen',
    )

    bridge_cmd = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        output='screen',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    diff_drive_base_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_base_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    cmd_vel_stamper_cmd = Node(
        package='wpr_simulation2',
        executable='cmd_vel_stamper.py',
        name='cmd_vel_stamper',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        pose_x_arg,
        pose_y_arg,
        pose_theta_arg,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn_robot_cmd,
                on_exit=[joint_state_broadcaster_spawner],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[diff_drive_base_controller_spawner],
            )
        ),
        robot_state_publisher_cmd,
        spawn_robot_cmd,
        bridge_cmd,
        cmd_vel_stamper_cmd,
    ])
