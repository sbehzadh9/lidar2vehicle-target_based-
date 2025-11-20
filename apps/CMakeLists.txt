cmake_minimum_required(VERSION 3.8)
project(Application)

# Find ROS2 packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Get OpenCV
find_package(OpenCV REQUIRED)

# Include directories
include_directories(${ROOT_DIR}/Sensor/LiDAR/include)
include_directories(${ROOT_DIR}/Calib/include)

# Set output directories
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${ROOT_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${ROOT_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${ROOT_DIR}/bin)

# Create ROS2 executable
add_executable(run_lidar2carcenter run_lidar2carcenter.cpp)

# Link libraries
target_link_libraries(run_lidar2carcenter 
    Calib 
    Lidar 
    ${OpenCV_LIBS}
)

# Add ROS2 dependencies
ament_target_dependencies(run_lidar2carcenter
    rclcpp
    tf2_ros
    tf2_geometry_msgs
)

# Install executable
install(TARGETS
    run_lidar2carcenter
    DESTINATION lib/lidar2vehicle_calibration
)
