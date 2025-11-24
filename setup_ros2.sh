#!/bin/bash

# Setup script for ROS 2 development
# Source this script before building or running the project

# Detect ROS 2 installation
if [ -f "/opt/ros/humble/setup.bash" ]; then
    echo "Sourcing ROS 2 Humble..."
    source /opt/ros/humble/setup.bash
elif [ -f "/opt/ros/iron/setup.bash" ]; then
    echo "Sourcing ROS 2 Iron..."
    source /opt/ros/iron/setup.bash
elif [ -f "/opt/ros/jazzy/setup.bash" ]; then
    echo "Sourcing ROS 2 Jazzy..."
    source /opt/ros/jazzy/setup.bash
elif [ -f "/opt/ros/foxy/setup.bash" ]; then
    echo "Sourcing ROS 2 Foxy..."
    source /opt/ros/foxy/setup.bash
else
    echo "ERROR: No ROS 2 installation found!"
    echo "Please install ROS 2 first:"
    echo "  https://docs.ros.org/en/humble/Installation.html"
    return 1
fi

echo "ROS 2 environment ready!"
echo "ROS_DISTRO: $ROS_DISTRO"
echo ""
echo "Next steps:"
echo "  1. Build: ./build_ros2.sh"
echo "  2. Source workspace: source install/setup.bash"
echo "  3. Run tools: ros2 run point_cloud_extractor point_cloud_extractor <bag> <output>"
