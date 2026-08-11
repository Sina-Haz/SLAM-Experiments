#ifndef LIB3D
#define LIB3D

#include <Eigen/Geometry>
#include <vector>

// Read poses from TUM-style file (i.e. format should be time_i, pose_i per row)
std::vector<Eigen::Isometry3d, Eigen::aligned_allocator<Eigen::Isometry3d>>
ReadTrajectory(std::string fpath);

// use custom Eigen allocator since its optimized SIMD operations require data
// to be w/in specific memory bounds
void DrawTrajectory(
    std::vector<Eigen::Isometry3d, Eigen::aligned_allocator<Eigen::Isometry3d>>
        poses);

#endif
