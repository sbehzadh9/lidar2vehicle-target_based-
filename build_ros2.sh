#!/bin/bash

# ROS 2 Build Script for lidar2vehicle calibration
# This script builds the project using colcon

echo "Building ROS 2 workspace..."

# Source ROS 2 environment if not already sourced
if [ -z "$ROS_DISTRO" ]; then
    echo "ROS_DISTRO not set. Please source your ROS 2 installation first:"
    echo "  source /opt/ros/humble/setup.bash  # or your ROS 2 distro"
    exit 1
fi

echo "Using ROS 2 distro: $ROS_DISTRO"

# Build with colcon
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

if [ $? -eq 0 ]; then
    echo ""
    echo "Build successful!"
    echo ""
    echo "To use the workspace, source it with:"
    echo "  source install/setup.bash"
    echo ""
    echo "Then you can run the tools:"
    echo "  ros2 run point_cloud_extractor point_cloud_extractor <bag_file> <output_dir>"
    echo "  ./bin/run_lidar <pcd_directory> <config_file>"
else
    echo ""
    echo "Build failed. Please check the error messages above."
    exit 1
fi
