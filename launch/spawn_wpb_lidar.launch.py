#!/usr/bin/env python3
#
# Modified for ROS2 Jazzy + Gazebo Harmonic
# Original Authors: Zhang Wanjie

import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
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
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        output='screen',
    )

    odom_tf_broadcaster_cmd = Node(
        package='wpr_simulation2',
        executable='odom_tf_broadcaster.py',
        name='odom_tf_broadcaster',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        pose_x_arg,
        pose_y_arg,
        pose_theta_arg,
        robot_state_publisher_cmd,
        spawn_robot_cmd,
        bridge_cmd,
        odom_tf_broadcaster_cmd,
    ])
