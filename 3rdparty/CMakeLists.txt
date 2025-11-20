project(3rdparty)
find_package(Boost REQUIRED filesystem system)
include_directories(${BOOST_INCLUDE_DIRS})

add_subdirectory(eigen3)
add_subdirectory(ceres)
add_subdirectory(jsoncpp)
