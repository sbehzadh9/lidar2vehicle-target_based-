cmake_minimum_required(VERSION 3.8)
project(point_cloud_extractor)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)

find_package(PCL REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(point_cloud_extractor src/point_cloud_extractor.cpp)

ament_target_dependencies(point_cloud_extractor
  rclcpp
  rosbag2_cpp
  rosbag2_storage
  sensor_msgs
  pcl_ros
  pcl_conversions
)

target_link_libraries(point_cloud_extractor
  ${PCL_LIBRARIES}
)

install(TARGETS
  point_cloud_extractor
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
