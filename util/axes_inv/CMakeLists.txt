cmake_minimum_required(VERSION  2.8)
project(axes_inverter)

# Set C++ standard
SET(CMAKE_CXX_STANDARD 11)
add_compile_options(-std=c++11)
set(CMAKE_CXX_STANDARD_REQUIRED True)

# Find Boost
find_package(Boost REQUIRED COMPONENTS filesystem)

# Find PCL
find_package(PCL 1.7.2 EXACT)

# Include PCL directories
include_directories(${PCL_INCLUDE_DIRS})

# Link PCL libraries
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

# Add your source file
add_executable(axes_inverter axes_inv.cpp)

# Link Boost and PCL libraries to your target
target_link_libraries(axes_inverter ${PCL_LIBRARIES} Boost::filesystem)

