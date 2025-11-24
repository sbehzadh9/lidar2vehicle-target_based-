#!/bin/bash

# Quick Start Guide for ROS 2 Migration
# =====================================

echo "==================================="
echo "ROS 2 Migration Quick Start"
echo "==================================="
echo ""

# Check if ROS 2 is installed
if ! command -v ros2 &> /dev/null; then
    echo "❌ ROS 2 is not installed!"
    echo ""
    echo "Install ROS 2 Humble (recommended for Ubuntu 22.04):"
    echo "  sudo apt update"
    echo "  sudo apt install software-properties-common"
    echo "  sudo add-apt-repository universe"
    echo "  sudo apt update && sudo apt install curl -y"
    echo "  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg"
    echo "  echo \"deb [arch=\$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu \$(. /etc/os-release && echo \$UBUNTU_CODENAME) main\" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null"
    echo "  sudo apt update"
    echo "  sudo apt install ros-humble-desktop"
    echo ""
    exit 1
fi

echo "✅ ROS 2 is installed"
echo ""

# Check if dependencies are installed
echo "Checking dependencies..."
MISSING_DEPS=()

if ! dpkg -l | grep -q "ros-.*-pcl-ros"; then
    MISSING_DEPS+=("ros-\$ROS_DISTRO-pcl-ros")
fi

if ! dpkg -l | grep -q "ros-.*-rosbag2"; then
    MISSING_DEPS+=("ros-\$ROS_DISTRO-rosbag2")
fi

if ! dpkg -l | grep -q "libpcl-dev"; then
    MISSING_DEPS+=("libpcl-dev")
fi

if [ ${#MISSING_DEPS[@]} -gt 0 ]; then
    echo "❌ Missing dependencies:"
    printf '  - %s\n' "${MISSING_DEPS[@]}"
    echo ""
    echo "Install with:"
    echo "  source /opt/ros/humble/setup.bash  # or your ROS distro"
    echo "  sudo apt install \\"
    echo "    ros-\$ROS_DISTRO-pcl-ros \\"
    echo "    ros-\$ROS_DISTRO-pcl-conversions \\"
    echo "    ros-\$ROS_DISTRO-cv-bridge \\"
    echo "    ros-\$ROS_DISTRO-rosbag2 \\"
    echo "    ros-\$ROS_DISTRO-rosbag2-storage \\"
    echo "    libpcl-dev \\"
    echo "    libeigen3-dev \\"
    echo "    libopencv-dev \\"
    echo "    libjsoncpp-dev \\"
    echo "    libboost-all-dev"
    echo ""
    exit 1
else
    echo "✅ All dependencies appear to be installed"
    echo ""
fi

echo "==================================="
echo "Build Instructions"
echo "==================================="
echo ""
echo "1. Source ROS 2:"
echo "   source ./setup_ros2.sh"
echo ""
echo "2. Build the project:"
echo "   ./build_ros2.sh"
echo ""
echo "3. Source the workspace:"
echo "   source install/setup.bash"
echo ""
echo "4. Run tools:"
echo "   ros2 run point_cloud_extractor point_cloud_extractor <bag_file> <output_dir>"
echo ""
echo "==================================="
echo "For detailed migration info, see:"
echo "  - ROS2_MIGRATION.md"
echo "==================================="
