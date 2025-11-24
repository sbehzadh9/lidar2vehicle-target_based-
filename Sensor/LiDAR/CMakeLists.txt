cmake_minimum_required(VERSION 3.5)
project(Lidar)

set(CMAKE_BUILD_TYPE "Debug")
set(CMAKE_CXX_FLAGS "-std=gnu++14")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall")

# Use system libraries - Eigen is header-only and included via find_package(Eigen3) in root
# include_directories(${3RDPARTY_DIR}/eigen3)
# include_directories(${3RDPARTY_DIR}/ceres/include)

## Get OpenCV (accept any version 3.x or 4.x)
find_package(OpenCV REQUIRED)

## Get boost
find_package(Boost REQUIRED filesystem system)

# set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fopenmp")
# find_package(OpenMP)

## Get boost
# find_package(Boost REQUIRED filesystem system)
# include_directories(${BOOST_INCLUDE_DIRS})

# find_package(PCL REQUIRED)
#find_package(VTK REQUIRED
#    PATHS "${3RDPARTY_DIR}/VTK-8.2")
#find_package(PCL REQUIRED
#    PATHS "${3RDPARTY_DIR}/pcl-1.9.1")
# Get PCL
find_package(PCL 1.9 REQUIRED 
             PATHS "/usr/local/pcl-1.9/share/pcl-1.9/" NO_DEFAULT_PATH)
#include_directories(${PCL_INCLUDE_DIRS})
#link_directories(${PCL_LIBRARY_DIRS})
#add_definitions(${PCL_DEFINITIONS})
include_directories(${PROJECT_SOURCE_DIR}/include)
include_directories(${PROJECT_SOURCE_DIR}/src)

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${ROOT_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${ROOT_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${ROOT_DIR}/bin)

file(GLOB_RECURSE PARSER_PATH src/*.cpp)
add_library(${PROJECT_NAME} SHARED ${PARSER_PATH})
target_include_directories(${PROJECT_NAME} PUBLIC
    ${BOOST_INCLUDE_DIRS}
    #${OpenCV_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME} PUBLIC
    ${CERES_LIBRARIES}
    jsoncpp
    ${PCL_LIBRARIES}
    #${OpenCV_LIBS}
    ${Boost_LIBRARIES}
)


