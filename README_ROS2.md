# ROS2 Migration Guide for LiDAR2Vehicle Calibration

This project has been migrated to ROS2. This guide explains how to build and use the ROS2 version.

## Prerequisites

- ROS2 (Humble/Iron/Jazzy recommended)
- OpenCV (3.3.1 or compatible)
- PCL (1.9 or compatible)
- Eigen3
- Ceres Solver
- JSONCpp

## Building the Package

1. **Source your ROS2 workspace:**
   ```bash
   source /opt/ros/<your-ros2-distro>/setup.bash
   ```

2. **Build the package:**
   ```bash
   mkdir -p ~/ros2_ws/src
   cd ~/ros2_ws/src
   # Copy or clone this repository here
   cd ~/ros2_ws
   colcon build --packages-select lidar2vehicle_calibration
   source install/setup.bash
   ```

## Usage

### Running the Node Directly

```bash
ros2 run lidar2vehicle_calibration run_lidar2carcenter --ros-args \
  -p pcds_dir:=/path/to/pcds/directory \
  -p config_file:=/path/to/config/parameters_l2v.json \
  -p publish_tf:=true \
  -p parent_frame:=vehicle_frame \
  -p child_frame:=lidar_frame
```

### Using the Launch File

```bash
ros2 launch lidar2vehicle_calibration lidar2carcenter_calibration.launch.py \
  pcds_dir:=/path/to/pcds/directory \
  config_file:=/path/to/config/parameters_l2v.json \
  publish_tf:=true \
  parent_frame:=vehicle_frame \
  child_frame:=lidar_frame
```

## Parameters

- `pcds_dir` (string, required): Directory containing PCD files
- `config_file` (string, default: `./config/parameters_l2v.json`): Path to configuration JSON file
- `publish_tf` (bool, default: `true`): Whether to publish the calibration result as a TF transform
- `parent_frame` (string, default: `vehicle_frame`): Parent frame name for TF
- `child_frame` (string, default: `lidar_frame`): Child frame name for TF

## Differences from Non-ROS2 Version

1. **Node-based Architecture**: The main executable is now a ROS2 node that can be controlled via parameters
2. **TF Support**: The calibration result can be automatically published as a TF transform
3. **Parameterized Configuration**: Configuration can be passed via ROS2 parameters or launch files
4. **Standard ROS2 Logging**: Uses ROS2 logging (RCLCPP_INFO, RCLCPP_ERROR, etc.) instead of std::cout

## Troubleshooting

1. **Package.xml Tag Issue**: If you see an error about `<n>` tag, manually edit `package.xml` and replace `<n>` with `<name>` and `</n>` with `</name>`.

2. **Missing Dependencies**: Install ROS2 dependencies:
   ```bash
   sudo apt-get install ros-<distro>-tf2-ros ros-<distro>-tf2-geometry-msgs
   ```

3. **Build Errors**: Make sure all dependencies are installed:
   ```bash
   sudo apt-get install libopencv-dev libpcl-dev libeigen3-dev libjsoncpp-dev
   ```

## Configuration

The configuration file format remains the same as the non-ROS2 version. See `config/parameters_l2v.json` for an example.

