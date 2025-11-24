cmake_minimum_required(VERSION 3.5)
project(Calib)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++11")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall")



# Use system libraries - Eigen is header-only and included via find_package(Eigen3) in root
# include_directories(${3RDPARTY_DIR}/eigen3)
# include_directories(${3RDPARTY_DIR}/ceres/include)

## Get OpenCV (accept any version 3.x or 4.x)
find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

## Get OpenMP
# find_package(OpenMP)

# ## Get boost
# find_package(Boost REQUIRED filesystem system)
# include_directories(${BOOST_INCLUDE_DIRS})

include_directories(${PROJECT_SOURCE_DIR}/include)
include_directories(${PROJECT_SOURCE_DIR}/src)

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${ROOT_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${ROOT_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${ROOT_DIR}/bin)



file(GLOB_RECURSE PARSER_PATH src/*.cpp)
add_library(${PROJECT_NAME} SHARED ${PARSER_PATH} ${CAM} ${GPL})
target_link_libraries(${PROJECT_NAME} ${CERES_LIBRARIES} jsoncpp ${OpenCV_LIBS})


