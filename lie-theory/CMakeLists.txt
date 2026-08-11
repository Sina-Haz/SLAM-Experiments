cmake_minimum_required(VERSION 3.10)

project(LieTheory)
# for better lsp support
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Sophus REQUIRED)
find_package(Eigen3  REQUIRED )
find_package(Pangolin REQUIRED)

# Check if pangolin exports Pangolin::Pangolin, imported target
find_package(Pangolin REQUIRED)
get_property(_targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
message(STATUS "Targets: ${_targets}")

# Global include not necessary, will instead target it to specific code
# include_directories(${Pangolin_INCLUDE_DIRS})

# This part won't work b/c sophus doesn't set this variable
# and instead you need to link the interface (??)
# include_directories(${Sophus_INCLUDE_DIRS}) # sophus is header only
# message(STATUS "Sophus_INCLUDE_DIRS: ${Sophus_INCLUDE_DIRS}")


# as seen in Sophhus/examples/CMakeLists.txt
# PRIVATE means dependency isn't passed to consumers of target
add_executable(useSophus useSophus.cpp)
target_link_libraries(useSophus PRIVATE Sophus::Sophus)

add_library(trajError trajError.cpp)
target_include_directories(trajError PUBLIC ${Pangolin_INCLUDE_DIRS})
target_link_libraries(trajError PUBLIC
${Pangolin_LIBRARIES}
Sophus::Sophus
Eigen3::Eigen
)

add_executable(showTrajError showTrajErr.cpp)
target_link_libraries(showTrajError PRIVATE
  trajError
)

# As you may recall, need this so it resolves dynamic library import w/ pangolin
set_target_properties(trajError PROPERTIES
    BUILD_RPATH /usr/local/lib
    INSTALL_RPATH /usr/local/lib)
