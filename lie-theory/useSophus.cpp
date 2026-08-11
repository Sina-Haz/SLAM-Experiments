#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <sophus/so3.hpp>

using namespace std;
using namespace Eigen;

int main() {
  // step 1: create rotation matrix & quaternion from axis-angle
  Matrix3d R =
      Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d(0, 0, 1)).toRotationMatrix();
  Quaterniond q(R);

  Sophus::SO3d SO3_R(R);
  Sophus::SO3d SO3_q(q);
  cout << "SO(3) from matrix:\n " << SO3_R.matrix() << endl;
  cout << "SO(3) from quat:\n " << SO3_q.matrix() << endl;
  cout << "same!" << endl;

  // step 2: Use log() map to map SO3 elt. to so3 (get skew-symmetric matrix or
  // axis angle back)
  Vector3d so3 = SO3_R.log();
  // Sophus::SO3d so3_hat = Sophus::SO3d::hat(so3); -> THIS CAUSES ERROR!
  // SKEW-SYMMETRIC matrix != SO(3) elt
  Matrix3d so3_hat = Sophus::SO3d::hat(so3);
  cout << "so3 elt should be same as axis angle we fed in to create R. so3 =\n "
       << so3 << "\naxis-angle = \n"
       << Vector3d(0, 0, 1) * M_PI_2 << endl;
  cout << "so3 elt as skew symmetric matrix:\n " << so3_hat << endl;
  cout << "Apply sophus vee operator to go back from skew-symmetric to "
          "matrix:\n "
       << Sophus::SO3d::vee(so3_hat.transpose()) << endl;
}
