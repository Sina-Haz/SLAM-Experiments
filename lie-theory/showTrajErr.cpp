#include <string>
#include <unistd.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pangolin/pangolin.h>
#include <sophus/se3.hpp>

#include "trajError.h"

using namespace std;

int main() {
  string gt_path = "./data/gt.txt";
  string est_path = "./data/est.txt";
  auto gt_poses = ReadTrajectory(gt_path);
  auto est_poses = ReadTrajectory(est_path);

  double abs_pose_err = AbsoluteTrajectoryError(gt_poses, est_poses);
  cout << "Absolute Pose Error: " << abs_pose_err << endl;

  double avg_trans_err = AverageTranslationError(gt_poses, est_poses);
  cout << "Average Translation Error: " << avg_trans_err << endl;

  DrawCompareTrajectories(gt_poses, est_poses);
  return 0;
}
