// Library File where we define methods to compute:
// Absolute Trajectory Error, Avg Translational Error, relative pose error, etc.
#include <fstream>
#include <stdexcept>
#include <unistd.h>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pangolin/pangolin.h>
#include <sophus/se3.hpp>

typedef std::vector<Sophus::SE3d, Eigen::aligned_allocator<Sophus::SE3d>>
    TrajectoryType;

// We use const TrajectoryType and pass by reference s.t. its clear that the
// function Is not changing the input variables but is only computing something
// based on them

/**
 * Read TUM formatted file into a list of poses
 **/
TrajectoryType ReadTrajectory(const std::string &fpath) {
  TrajectoryType poses;

  // Using generic fstream type to better understand file R/W in C++ (ifstream,
  // ofstream are shorthands)
  std::fstream file(fpath, std::ios::in);
  if (!file) {
    throw std::runtime_error("Couldn't find file: " + fpath);
  }

  double time, tx, ty, tz, qx, qy, qz, qw;

  // Use this pattern since EOF only returns True after failed read
  // Read each number into variables (expected format is these vars sep by
  // whitespace)
  while (file >> time >> tx >> ty >> tz >> qx >> qy >> qz >> qw) {

    // Be careful! Eigen's Quaternion constructor takes in order w, x, y, z
    Eigen::Matrix3d Rot = Eigen::Quaterniond(qw, qx, qy, qz).toRotationMatrix();
    Eigen::Vector3d trans(tx, ty, tz);
    Sophus::SE3d pose_i(Rot, trans);

    // vector class method that adds elt to end of dynamic arr
    poses.push_back(pose_i);
  }
  std::cout << "Read " << poses.size() << " poses" << std::endl;
  return poses;
}
/**
 * Draw ground truth and estimated trajectories in the same window
 * Use red for estimated Trajectory
 * Use blue for gt Trajectory
 **/
void DrawCompareTrajectories(const TrajectoryType &gt,
                             const TrajectoryType &est) {
  pangolin::CreateWindowAndBind("Trajectory Viewer", 1024, 768);

  // Now that gl bound to window apply following:
  glEnable(GL_DEPTH_TEST); // allows for 3d depth perception
  glEnable(GL_BLEND);      // Allows for transparency/see-thru
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

  // init cam state
  pangolin::OpenGlRenderState s_cam(
      pangolin::ProjectionMatrix(1024, 768, 500, 500, 512, 389, 0.1, 1000),
      pangolin::ModelViewLookAt(0, -0.1, -1.8, 0, 0, 0, 0.0, -1.0, 0.0));

  pangolin::View &d_cam = pangolin::CreateDisplay()
                              .SetBounds(0.0, 1.0, pangolin::Attach::Pix(175),
                                         1.0, -1024.0f / 768.0f)
                              .SetHandler(new pangolin::Handler3D(s_cam));

  while (pangolin::ShouldQuit() == false) {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    d_cam.Activate(s_cam);
    glClearColor(1.0f, 1.0f, 1.0f, 1.0f);

    glLineWidth(2);
    for (size_t i = 0; i < gt.size() - 1; i++) {
      glColor3f(0.0f, 0.0f, 1.0f); // blue for ground truth
      glBegin(GL_LINES);
      auto p1 = gt[i], p2 = gt[i + 1];

      // Create line segments b/w pose_i, pose_i+1
      glVertex3d(p1.translation()[0], p1.translation()[1], p1.translation()[2]);
      glVertex3d(p2.translation()[0], p2.translation()[1], p2.translation()[2]);
      glEnd();
    }

    for (size_t i = 0; i < est.size() - 1; i++) {
      glColor3f(1.0f, 0.0f, 0.0f); // red for estimated
      glBegin(GL_LINES);
      auto p1 = est[i], p2 = est[i + 1];
      glVertex3d(p1.translation()[0], p1.translation()[1], p1.translation()[2]);
      glVertex3d(p2.translation()[0], p2.translation()[1], p2.translation()[2]);
      glEnd();
    }

    pangolin::FinishFrame();
    usleep(5000); // sleep 5 ms
  }
}

/**
 * Compute RMSE b/w gt and est by comparing entire pose per timestep
 * Unlike avg translational error which only compares translational component
 * across timesteps
 **/
double AbsoluteTrajectoryError(const TrajectoryType &gt,
                               const TrajectoryType &est) {
  double rmse = 0.0;
  // DEBUG: Checking rotation error
  double rot_err = 0.0;

  int m = gt.size(), n = est.size();
  if (n != m) {
    throw std::runtime_error(
        "Cannot compare trajectories of different length. Estimated length= " +
        std::to_string(n) + ", gt length = " + std::to_string(m));
  }

  for (int i = 0; i < n; i++) {
    auto T1 = gt[i], T2 = est[i];
    auto xi = (T1.inverse() * T2).log();

    // DEBUG: get rotational comp of diff vector in Lie Algebra and sum up its
    // norm:
    Eigen::Vector3d phi = xi.tail<3>();
    rot_err += phi.norm();

    double err = xi.norm();
    err = err * err;
    rmse += err;
  }
  std::cout << "Sum of all rotation errors from lie algebra diff vector: "
            << rot_err << std::endl;
  rmse /= double(n);
  return sqrt(rmse);
}

/**
 * Compute RMSE b/w gt and est pose, only considering relative translational err
 **/
double AverageTranslationError(const TrajectoryType &gt,
                               const TrajectoryType &est) {
  double rmse = 0.;

  int m = gt.size(), n = est.size();
  if (n != m) {
    throw std::runtime_error(
        "Cannot compare trajectories of different length. Estimated length= " +
        std::to_string(n) + ", gt length = " + std::to_string(m));
  }

  for (int i = 0; i < n; i++) {
    auto T1 = gt[i], T2 = est[i];
    // This gives relative translation b/w gt & est pose in T1 (gt pose) local
    // frame (not important for scalar err calc) Not the same as just getting
    // gt[i][:3] - est[i][:3] since that would be translation difference w/o
    // rotation applied (so this is R_1^T * (t2 - t1))
    auto trans = (T1.inverse() * T2).translation();
    double err = trans.squaredNorm();
    rmse += err;
  }

  rmse /= double(n);
  return sqrt(rmse);
}
