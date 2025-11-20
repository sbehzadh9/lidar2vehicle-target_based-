cmake_minimum_required(VERSION 3.5)
project(factory_calib)

set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=gnu++14 -w -fopenmp -O3 -msse -msse2 -msse3 -msse4 -msse4a -fpermissive")
LIST(APPEND CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake_modules)

# set the OpenCV DIR
# set(OpenCV_DIR /usr/local/share/OpenCV)
# find_package(OpenCV REQUIRED)
# find_package(PCL REQUIRED)
# find_package(Eigen3 REQUIRED)
# find_package(Boost REQUIRED)

# include_directories(.)
# include_directories(${EIGEN3_INCLUDE_DIR})
# include_directories(${PCL_INCLUDE_DIRS})
# include_directories(${OpenCV_INCLUDE_DIRS})

# list(REMOVE_ITEM PCL_LIBRARIES "vtkproj4")

# add_definitions(${PCL_DEFINITIONS})

set(3RDPARTY_DIR ${CMAKE_SOURCE_DIR}/3rdparty)
set(ROOT_DIR ${PROJECT_SOURCE_DIR})

set(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)

add_subdirectory(3rdparty)
add_subdirectory(Calib)
add_subdirectory(Sensor)
add_subdirectory(apps)
