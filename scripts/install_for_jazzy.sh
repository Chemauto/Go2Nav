#!/bin/bash
# Install dependencies for ROS2 Jazzy + Gazebo Harmonic
# Modified from the original Humble version

# Copy models/meshes/worlds to Gazebo search path
mkdir -p ~/.gz/sim/worlds
mkdir -p ~/.gz/sim/models
cp -r ../models ~/.gz/sim/models/wpr_simulation2_models
cp -r ../meshes ~/.gz/sim/models/wpr_simulation2_meshes
cp -r ../worlds ~/.gz/sim/worlds/

sudo apt update -y
# Gazebo Harmonic (ros_gz)
sudo apt install -y ros-jazzy-ros-gz-sim
sudo apt install -y ros-jazzy-ros-gz-bridge
# SLAM & Navigation
sudo apt install -y ros-jazzy-slam-toolbox
sudo apt install -y ros-jazzy-teleop-twist-keyboard
sudo apt install -y ros-jazzy-navigation2
sudo apt install -y ros-jazzy-nav2-bringup
# Control
sudo apt install -y ros-jazzy-ros2-control
sudo apt install -y ros-jazzy-ros2-controllers
sudo apt install -y ros-jazzy-gz-ros2-control
# Perception & utilities
sudo apt install -y ros-jazzy-pcl-ros
sudo apt install -y ros-jazzy-xacro
sudo apt install -y ros-dev-tools
sudo apt install -y python3-pip
sudo apt install -y python3-colcon-common-extensions
sudo apt install -y python3-argcomplete
