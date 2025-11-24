# ROS 2 Migration Guide

This document explains the ROS 1 to ROS 2 migration that has been completed for this project.

## What Changed

### Build System
- **Old (ROS 1)**: `catkin` build system
- **New (ROS 2)**: `ament_cmake` build system with `colcon`

### Key Files Modified

1. **`package.xml`** (NEW)
   - Added ROS 2 format package manifest
   - Dependencies: `rclcpp`, `rosbag2_cpp`, `sensor_msgs`, etc.

2. **`CMakeLists.txt`** (ROOT)
   - Replaced `catkin` with `ament_cmake`
   - Updated C++14 to C++17
   - Added ROS 2 package dependencies

3. **`util/bag2pcd/`** (MAJOR CHANGES)
   - CMakeLists.txt: Updated for `ament_cmake`
   - src/point_cloud_extractor.cpp: Complete rewrite for ROS 2
     - `rosbag::Bag` → `rosbag2_cpp::readers::SequentialReader`
     - `sensor_msgs::PointCloud2` → `sensor_msgs::msg::PointCloud2`
     - `boost::filesystem` → `std::filesystem` (C++17)

4. **`prepare_data.sh`**
   - Removed `roscore` / ROS master management (not needed in ROS 2)
   - Updated bag processing command for ROS 2

5. **`build_ros2.sh`** (NEW)
   - Colcon build script for ROS 2 workspace

## How to Build

### Prerequisites

1. **Install ROS 2** (Humble or later recommended)
   ```bash
   # Example for Ubuntu 22.04 + ROS 2 Humble
   sudo apt update
   sudo apt install ros-humble-desktop
   ```

2. **Install Dependencies**
   ```bash
   sudo apt install \
     ros-humble-pcl-ros \
     ros-humble-pcl-conversions \
     ros-humble-cv-bridge \
     ros-humble-rosbag2 \
     ros-humble-rosbag2-storage \
     libpcl-dev \
     libeigen3-dev \
     libopencv-dev \
     libjsoncpp-dev \
     libboost-all-dev
   ```

3. **Source ROS 2**
   ```bash
   source /opt/ros/humble/setup.bash
   ```

### Build Instructions

```bash
# Navigate to workspace
cd /home/mj/lidar2vehicle-target_based-

# Run build script
./build_ros2.sh

# Source the workspace
source install/setup.bash
```

## How to Use

### Converting ROS 2 Bags to PCD

```bash
# Run the point cloud extractor
ros2 run point_cloud_extractor point_cloud_extractor <bag_file> <output_dir>

# Example:
ros2 run point_cloud_extractor point_cloud_extractor ./data.db3 ./output_pcds
```

### Running Calibration

The main calibration tools remain unchanged as they don't depend on ROS APIs:

```bash
# Source workspace if not already done
source install/setup.bash

# Run lidar calibration
./bin/run_lidar <pcd_directory> ./config/parameters_l2v.json
```

## Key Differences Between ROS 1 and ROS 2

### No ROS Master
ROS 2 uses DDS (Data Distribution Service) for discovery. No need to run `roscore`.

### Bag Format
- **ROS 1**: `.bag` files (single file format)
- **ROS 2**: SQLite3 database (`.db3` files or directory with metadata)

### Message Types
- **ROS 1**: `sensor_msgs::PointCloud2`
- **ROS 2**: `sensor_msgs::msg::PointCloud2`

### API Changes
- `ros::init()` → `rclcpp::init()`
- `rosbag::Bag` → `rosbag2_cpp::readers::SequentialReader`
- `msg->header.stamp.nsec` → `msg->header.stamp.nanosec`

## Troubleshooting

### Build Errors

**Error**: `Could not find a package configuration file provided by "ament_cmake"`
- **Solution**: Make sure ROS 2 is installed and sourced: `source /opt/ros/humble/setup.bash`

**Error**: `PCL not found`
- **Solution**: `sudo apt install libpcl-dev ros-humble-pcl-ros`

### Runtime Errors

**Error**: `Failed to open bag file`
- **Solution**: Ensure your bag is in ROS 2 format. Convert ROS 1 bags using:
  ```bash
  ros2 bag convert -i input.bag -o output.db3
  ```

**Error**: `point_cloud_extractor not found`
- **Solution**: Make sure you sourced the workspace: `source install/setup.bash`

## Migration Checklist

- [x] Create `package.xml` for ROS 2
- [x] Update root `CMakeLists.txt` to use `ament_cmake`
- [x] Update `util/bag2pcd/CMakeLists.txt`
- [x] Migrate `point_cloud_extractor.cpp` to rosbag2 API
- [x] Update `prepare_data.sh` for ROS 2 commands
- [x] Create `build_ros2.sh` colcon build script
- [x] Verify no ROS 1 API calls in main application code

## Notes

- The core calibration algorithms (Ceres, PCL, OpenCV) remain unchanged
- Only the bag reading utility needed ROS API updates
- The main calibration executables (`run_lidar`, `run_lidar2carcenter`) don't use ROS APIs
