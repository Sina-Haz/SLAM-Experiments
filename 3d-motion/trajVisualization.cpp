// Idea is given trajectory file w/ each line = time, pos vec, quat, draw
// trajectory of a robot
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "3d-motion.h"

using namespace std;
using namespace Eigen;

string path = "../examples/trajectory.txt";

int main() {

  vector<Isometry3d, Eigen::aligned_allocator<Isometry3d>> poses;
  try {
    poses = ReadTrajectory(path);
  } catch (const runtime_error &e) {
    cerr << e.what() << endl;
    return 1;
  }
  DrawTrajectory(poses);
  return 0;
}