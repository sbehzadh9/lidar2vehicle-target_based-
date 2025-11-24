cmake_minimum_required(VERSION 3.5)
project(Application)

# set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=gnu++14")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall")

# Get OpenCV
find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

include_directories(${ROOT_DIR}/Sensor/LiDAR/include)
include_directories(${ROOT_DIR}/Calib/include)

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${ROOT_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${ROOT_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${ROOT_DIR}/bin)

add_executable(run_lidar2carcenter run_lidar2carcenter.cpp)
target_link_libraries(run_lidar2carcenter Calib Lidar ${OpenCV_LIBS} ${CERES_LIBRARIES})
