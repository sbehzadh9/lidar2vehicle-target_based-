cmake_minimum_required(VERSION 3.1)
project(point_cloud_extractor)
SET(CMAKE_CXX_STANDARD 11)
add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rosbag
  sensor_msgs
  pcl_ros
  pcl_conversions
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

find_package(PCL REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(point_cloud_extractor src/point_cloud_extractor.cpp)

target_link_libraries(point_cloud_extractor
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)
