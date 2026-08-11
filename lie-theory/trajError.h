#ifndef LIBTRAJERR
#define LIBTRAJERR

#include <pangolin/pangolin.h>
#include <sophus/se3.hpp>

#include <string>

typedef std::vector<Sophus::SE3d, Eigen::aligned_allocator<Sophus::SE3d>>
    TrajectoryType;

TrajectoryType ReadTrajectory(const std::string &fpath);

void DrawCompareTrajectories(const TrajectoryType &gt,
                             const TrajectoryType &est);

double AbsoluteTrajectoryError(const TrajectoryType &gt,
                               const TrajectoryType &est);

double AverageTranslationError(const TrajectoryType &gt,
                               const TrajectoryType &est);

#endif
