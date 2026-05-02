#!/usr/bin/env python3
#
# Copyright 2023 6-robot.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Authors: Zhang Wanjie

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    scene = LaunchConfiguration('scene', default='Scene0')
    auto_initial_pose = LaunchConfiguration('auto_initial_pose', default='true')
    spawn_pose_x = LaunchConfiguration('spawn_pose_x', default='-2.0')
    spawn_pose_y = LaunchConfiguration('spawn_pose_y', default='0.0')
    spawn_pose_theta = LaunchConfiguration('spawn_pose_theta', default='0.0')
    # The saved navigation map is offset from Gazebo world coordinates.
    initial_pose_x = LaunchConfiguration('initial_pose_x', default='0.475')
    initial_pose_y = LaunchConfiguration('initial_pose_y', default='-0.074')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw', default='0.0')
    
    launch_file_dir = os.path.join(get_package_share_directory('wpr_simulation2'), 'launch')

    home_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, 'robocup_home.launch.py')
        ),
        launch_arguments={
            'scene': scene,
            'pose_x': spawn_pose_x,
            'pose_y': spawn_pose_y,
            'pose_theta': spawn_pose_theta,
        }.items(),
    )

    behavior_tree = os.path.join(
        get_package_share_directory('wpr_simulation2'),
        'config',
        'behavior_tree.xml'
    )

    nav_param_file = os.path.join(
        get_package_share_directory('wpr_simulation2'),
        'config',
        'nav2_params.yaml'
    )

    nav2_launch_dir = os.path.join(
        get_package_share_directory('nav2_bringup'), 
        'launch'
    )

    def launch_navigation(context):
        scene_name = scene.perform(context)
        map_file = os.path.join(
            get_package_share_directory('wpr_simulation2'),
            'maps',
            f'{scene_name}.yaml'
        )
        if not os.path.isfile(map_file):
            raise FileNotFoundError(
                f"Navigation map for scene '{scene_name}' does not exist yet: {map_file}"
            )

        return [
            home_cmd,
            TimerAction(
                period=2.0,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource([nav2_launch_dir, '/bringup_launch.py']),
                        launch_arguments={
                            'map': map_file,
                            'use_sim_time': use_sim_time,
                            'params_file': nav_param_file}.items(),
                    )
                ],
            )
        ]

    initial_pose_cmd = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='wpr_simulation2',
                executable='initial_pose_publisher.py',
                name='initial_pose_publisher',
                output='screen',
                condition=IfCondition(auto_initial_pose),
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'initial_pose_x': initial_pose_x,
                    'initial_pose_y': initial_pose_y,
                    'initial_pose_yaw': initial_pose_yaw,
                }],
            )
        ],
    )

    rviz_cmd = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', [os.path.join(get_package_share_directory('wpr_simulation2'), 'rviz', 'navi.rviz')]]
        )

    ld = LaunchDescription()

    ld.add_action(DeclareLaunchArgument('use_sim_time', default_value='true'))
    ld.add_action(DeclareLaunchArgument('scene', default_value='Scene0'))
    ld.add_action(DeclareLaunchArgument('auto_initial_pose', default_value='true'))
    ld.add_action(DeclareLaunchArgument('spawn_pose_x', default_value='-2.0'))
    ld.add_action(DeclareLaunchArgument('spawn_pose_y', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('spawn_pose_theta', default_value='0.0'))
    ld.add_action(DeclareLaunchArgument('initial_pose_x', default_value='0.475'))
    ld.add_action(DeclareLaunchArgument('initial_pose_y', default_value='-0.074'))
    ld.add_action(DeclareLaunchArgument('initial_pose_yaw', default_value='0.0'))

    # Add the commands to the launch description
    ld.add_action(OpaqueFunction(function=launch_navigation))
    ld.add_action(initial_pose_cmd)
    ld.add_action(rviz_cmd)

    return ld
