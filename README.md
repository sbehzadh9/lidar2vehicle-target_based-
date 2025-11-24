# LiDAR to Vehicle Calibration (Target-Based)

Target-based LiDAR to vehicle calibration using circular hole pattern detection boards.

## Features

- **Target-based calibration**: Uses calibration boards with circular holes for precise alignment
- **ROS 2 compatible**: Migrated to ROS 2 Jazzy with modern C++17
- **Point cloud extraction**: Extract point clouds from ROS 2 bag files
- **Automated detection**: Automatic detection of calibration patterns in LiDAR data

## Requirements

- ROS 2 (Jazzy recommended, other distros should work)
- Ubuntu 22.04+ (24.04 recommended)
- Dependencies:
  - PCL (Point Cloud Library)
  - OpenCV 4.x
  - Ceres Solver 2.x
  - Eigen3
  - Boost

## Quick Start

### 1. Install Dependencies

```bash
sudo apt update
sudo apt install \
  ros-jazzy-desktop \
  ros-jazzy-pcl-ros \
  ros-jazzy-pcl-conversions \
  ros-jazzy-cv-bridge \
  ros-jazzy-rosbag2 \
  libpcl-dev \
  libceres-dev \
  libeigen3-dev \
  libopencv-dev \
  libjsoncpp-dev \
  libboost-all-dev
```

### 2. Build

```bash
# Source ROS 2
source /opt/ros/jazzy/setup.bash

# Build the project
./build_ros2.sh

# Source the workspace
source install/setup.bash
```

### 3. Extract Point Clouds from Bag

```bash
ros2 run point_cloud_extractor point_cloud_extractor <bag_file.db3> <output_dir>
```

### 4. Run Calibration

```bash
./bin/run_lidar2carcenter <pcd_directory> ./config/parameters_l2v.json
```

## Project Structure

```
├── apps/              # Main calibration applications
├── Calib/             # Calibration algorithms (PnP solver, optimization)
├── Sensor/LiDAR/      # LiDAR pattern detection
├── util/bag2pcd/      # ROS 2 bag to PCD conversion tool
├── config/            # Configuration files
├── data/              # Data directory for point clouds
└── 3rdparty/          # Third-party libraries (jsoncpp)
```

## Configuration

Edit `config/parameters_l2v.json` to adjust calibration parameters such as:
- Board dimensions
- Circle pattern specifications
- Detection thresholds
- Optimization parameters

## Workflow

1. **Data Collection**: Record ROS 2 bags containing LiDAR and camera data with visible calibration board
2. **Extract Point Clouds**: Use `point_cloud_extractor` to convert bag to PCD files
3. **Run Calibration**: Process PCD files to detect patterns and compute transformation
4. **Verify Results**: Check output extrinsic matrix and visualization

## Output

The calibration produces:
- `extrinsic_matrix.txt`: Transformation matrix from LiDAR to vehicle frame
- Visualization of detected patterns
- Residual error statistics

## Troubleshooting

**Build fails:**
- Ensure ROS 2 is sourced: `source /opt/ros/jazzy/setup.bash`
- Check all dependencies are installed

**Point cloud extractor not found:**
- Source workspace: `source install/setup.bash`

**Bag format error:**
- Ensure using ROS 2 bags (`.db3`), not ROS 1 (`.bag`)
- Convert ROS 1 bags: `ros2 bag convert -i old.bag -o new.db3`

## Migration Notes

This project was migrated from ROS 1 to ROS 2. See [ROS2_MIGRATION.md](ROS2_MIGRATION.md) for detailed migration information.

## License

MIT
