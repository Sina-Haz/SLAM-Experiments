cmake_minimum_required(VERSION 3.10)
project(eigen-basics)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
find_package(Eigen3 REQUIRED)
find_package(Pangolin REQUIRED)
include_directories(${Pangolin_INCLUDE_DIRS})
add_executable(basics eigenBasics.cpp)
add_executable(geometry useGeometry.cpp)
add_executable(coordTransf coordinateTransforms.cpp)
add_executable(trajVisualization trajVisualization.cpp)
target_link_libraries(trajVisualization ${Pangolin_LIBRARIES})
set_target_properties(trajVisualization PROPERTIES
    BUILD_RPATH /usr/local/lib
    INSTALL_RPATH /usr/local/lib)
