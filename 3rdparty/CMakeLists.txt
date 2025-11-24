project(3rdparty)

find_package(Boost REQUIRED filesystem system)
include_directories(${BOOST_INCLUDE_DIRS})

# Skip Eigen - use system version (header-only library)
# add_subdirectory(eigen3)

# Skip building Ceres from source - using system version
# add_subdirectory(ceres)

add_subdirectory(jsoncpp)
