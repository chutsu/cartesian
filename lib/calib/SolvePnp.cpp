#include "SolvePnp.hpp"

#include <cmath>
#include <limits>
#include <vector>

#include <opencv2/core/eigen.hpp>
#include <opencv2/geometry.hpp>

#include "../camera/CameraGeometry.hpp"
#include "../camera/CameraModel.hpp"
#include "../core/Geometry.hpp"
#include "../core/LinearAlgebra.hpp"
#include "../core/Transform.hpp"
#include "../factors/ParamBlock.hpp"

#include "CalibTarget.hpp"

namespace cartesian {

SolvePnp::SolvePnp(const CameraGeometry::Ptr &cam_geom_)
    : cam_geom{cam_geom_.get()} {}

SolvePnp::SolvePnp(const CameraGeometry &cam_geom_) : cam_geom{&cam_geom_} {}

/** Largest angle off the optical axis of the keypoints used [deg] */
static constexpr double MAX_ANGLE = 85.0;

int SolvePnp::estimate(const Vec2s &keypoints,
                       const Vec3s &object_points,
                       Mat4 &T_camera_object) {
  if (method == Method::CERES) {
    return estimate_ceres(keypoints, object_points, T_camera_object);
  }
  if (method == Method::EIGEN) {
    return estimate_eigen(keypoints, object_points, T_camera_object);
  }
  return estimate_opencv(keypoints, object_points, T_camera_object);
}

int SolvePnp::estimate_opencv(const Vec2s &keypoints,
                              const Vec3s &object_points,
                              Mat4 &T_camera_object) {
  assert(keypoints.size() == object_points.size());

  // Form object and image points
  const Vec2i resolution = cam_geom->resolution;
  const auto camera_model = cam_geom->camera_model;
  const VecX &intrinsic = cam_geom->intrinsic;
  const size_t N = keypoints.size();
  std::vector<cv::Point2f> img_pts;
  std::vector<cv::Point3f> obj_pts;

  for (size_t i = 0; i < N; i++) {
    // Check keypoint is valid
    const Vec2 z = keypoints[i];
    const bool x_ok = (z.x() >= 0 && z.x() <= resolution.x());
    const bool y_ok = (z.y() >= 0 && z.y() <= resolution.y());
    const bool valid = (x_ok && y_ok) ? true : false;
    if (valid == false) {
      continue;
    }

    // Skip keypoints too far off the optical axis. They cannot be undistorted
    // to a pinhole camera, but they are still used in the calibration, where
    // they are projected with the camera model
    Vec3 ray;
    camera_model->back_project(intrinsic, z, ray);
    if (rad2deg(acos(ray.z() / ray.norm())) > MAX_ANGLE) {
      continue;
    }

    // Keypoint
    // Note: SolvPnP assumes radtan which may not be true, therefore we have to
    // manually undistort the keypoints ourselves
    const Vec2 &kp = camera_model->undistort(intrinsic, z);
    img_pts.emplace_back(kp.x(), kp.y());

    // Object point
    const Vec3 &pt = object_points[i];
    obj_pts.emplace_back(pt.x(), pt.y(), pt.z());
  }

  if (img_pts.size() < 6) {
    return -1;
  }

  cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
  K.at<double>(0, 0) = intrinsic(0);
  K.at<double>(1, 1) = intrinsic(1);
  K.at<double>(0, 2) = intrinsic(2);
  K.at<double>(1, 2) = intrinsic(3);

  cv::Mat D = cv::Mat::zeros(4, 1, CV_64F);
  cv::Mat cv_rvec(3, 1, CV_64F);
  cv::Mat cv_tvec(3, 1, CV_64F);
  cv::solvePnP(obj_pts, img_pts, K, D, cv_rvec, cv_tvec);

  // Form relative tag pose as a 4x4 tfation matrix
  // -- Convert Rodrigues rotation vector to rotation matrix
  cv::Mat cv_R;
  cv::Rodrigues(cv_rvec, cv_R);
  // -- Form full transformation matrix
  Eigen::Matrix3d R;
  Eigen::Vector3d t;
  cv::cv2eigen(cv_R, R);
  cv::cv2eigen(cv_tvec, t);
  T_camera_object = tf(R, t);

  return 0;
}

/**
 * The pose T_CT of a planar target, its points p_T on the plane z = 0, from
 * the homography H of (x, y) to the rays `u` of their keypoints on the plane
 * z = 1: H = [r1 r2 t] up to scale, orthonormalized. False if it is singular.
 */
static bool homography_pose(const std::vector<Vec2> &xy,
                            const std::vector<Vec2> &u,
                            Mat4 &T_CT) {
  // The points centered and scaled, for the conditioning of the DLT
  const int n = xy.size();
  Vec2 c = Vec2::Zero();
  for (const Vec2 &p : xy) {
    c += p / n;
  }
  double d = 0.0;
  for (const Vec2 &p : xy) {
    d += (p - c).norm() / n;
  }
  if (d < 1e-12) {
    return false;
  }
  Mat3 N = Mat3::Identity();
  N(0, 0) = std::sqrt(2.0) / d;
  N(1, 1) = std::sqrt(2.0) / d;
  N.block<2, 1>(0, 2) = -N(0, 0) * c;

  // The DLT, two rows a correspondence, H of the right singular vector
  MatX A = MatX::Zero(2 * n, 9);
  for (int i = 0; i < n; i++) {
    const Vec3 p = N * Vec3{xy[i].x(), xy[i].y(), 1.0};
    const double x = u[i].x();
    const double y = u[i].y();
    A.row(2 * i) << p.transpose(), 0, 0, 0, -x * p.transpose();
    A.row(2 * i + 1) << 0, 0, 0, p.transpose(), -y * p.transpose();
  }
  const Eigen::JacobiSVD<MatX> svd{A, Eigen::ComputeFullV};
  const VecX h = svd.matrixV().col(8);
  Mat3 H;
  H << h(0), h(1), h(2), h(3), h(4), h(5), h(6), h(7), h(8);
  H = H * N;

  // H = s [r1 r2 t], the target in front of the camera, t.z > 0
  const double norm = 0.5 * (H.col(0).norm() + H.col(1).norm());
  if (norm < 1e-12) {
    return false;
  }
  double s = 1.0 / norm;
  if (H(2, 2) * s < 0.0) {
    s = -s;
  }
  Mat3 R;
  R.col(0) = s * H.col(0);
  R.col(1) = s * H.col(1);
  R.col(2) = R.col(0).cross(R.col(1));
  const auto uv = Eigen::ComputeFullU | Eigen::ComputeFullV;
  const Eigen::JacobiSVD<Mat3> svd_R{R, uv};
  const Mat3 C = svd_R.matrixU() * svd_R.matrixV().transpose();
  if (C.determinant() < 0.0) {
    return false;
  }
  T_CT = tf(C, Vec3{s * H.col(2)});
  return true;
}

/**
 * The reprojection error `r` of the target point `p_T` at the pose `T` against
 * its keypoint `z`, and with `J` its Jacobian w.r.t. a change [dr, da] of the
 * pose, r + dr and C * exp(da). The projection also of a point out of the
 * image, the residual of every point continuous. False if it is not finite.
 */
static bool reprojection(const CameraGeometry &camera,
                         const Mat4 &T,
                         const Vec3 &p_T,
                         const Vec2 &z,
                         Vec2 &r,
                         Eigen::Matrix<double, 2, 6> *J = nullptr) {
  const Vec3 p_C = tf_point(T, p_T);
  Vec2 z_hat;
  camera.project(p_C, z_hat);
  if (z_hat.allFinite() == false) {
    return false;
  }
  r = z_hat - z;
  if (J) {
    Eigen::Matrix<double, 3, 6> J_pose;
    J_pose << Mat3::Identity(), -tf_rot(T) * skew(p_T);
    *J = camera.project_jacobian(p_C) * J_pose;
  }
  return true;
}

/**
 * The initial pose `T_CT` of the points of a planar target from their
 * keypoints, of the homography in a virtual camera V that looks at the
 * target along the mean ray of the keypoints: on its plane z = 1 the rays are
 * near its axis, also of a target seen 90 degrees or more off the axis of a
 * fisheye camera, where their plane z = 1 is far out or behind. False if the
 * points are not on the plane z = 0, or the homography is singular.
 */
static bool initial_pose(const CameraGeometry &camera,
                         const Vec2s &keypoints,
                         const Vec3s &object_points,
                         Mat4 &T_CT) {
  // The unit rays of the keypoints
  const int n = keypoints.size();
  const auto &model = camera.camera_model;
  std::vector<Vec3> rays(n);
  Vec3 mean = Vec3::Zero();
  for (int i = 0; i < n; i++) {
    if (std::abs(object_points[i].z()) > 1e-9) {
      return false; // Not a planar target
    }
    model->back_project(camera.intrinsic, keypoints[i], rays[i]);
    rays[i].normalize();
    mean += rays[i];
  }
  if (mean.norm() < 1e-9) {
    return false;
  }

  // The homography in the virtual camera, its pose in the camera
  const Quat q_VC = Quat::FromTwoVectors(mean, Vec3::UnitZ());
  const Mat3 C_VC = q_VC.toRotationMatrix();
  std::vector<Vec2> xy;
  std::vector<Vec2> u;
  for (int i = 0; i < n; i++) {
    const Vec3 ray_V = C_VC * rays[i];
    if (ray_V.z() > 0.1) {
      xy.push_back(object_points[i].head<2>());
      u.push_back(ray_V.head<2>() / ray_V.z());
    }
  }
  Mat4 T_VT;
  if (xy.size() < 4 || homography_pose(xy, u, T_VT) == false) {
    return false;
  }
  T_CT = tf(Mat3{C_VC.transpose()}, Vec3::Zero()) * T_VT;
  return true;
}

/** The reprojection error of a target point at the pose `T0` plus [dr, da] */
struct PnpResidual : ceres::SizedCostFunction<2, 6> {
  const CameraGeometry &camera;
  const Vec7 T0;
  const Vec3 p_T;
  const Vec2 z;

  PnpResidual(const CameraGeometry &camera,
              const Vec7 &T0,
              const Vec3 &p_T,
              const Vec2 &z)
      : camera{camera}, T0{T0}, p_T{p_T}, z{z} {}

  bool Evaluate(double const *const *x, double *r, double **J) const override {
    Vec7 T_x;
    ParamBlock::plus(ParamBlock::EXTRINSIC, T0.data(), x[0], T_x.data());
    Vec2 res;
    Eigen::Matrix<double, 2, 6> J_x;
    const bool want_J = (J && J[0]);
    if (!reprojection(camera, tf(T_x), p_T, z, res, want_J ? &J_x : nullptr)) {
      return false;
    }
    Eigen::Map<Vec2>{r} = res;
    if (want_J) {
      using Mat26 = Eigen::Matrix<double, 2, 6, Eigen::RowMajor>;
      Eigen::Map<Mat26>{J[0]} = J_x;
    }
    return true;
  }
};

int SolvePnp::estimate_ceres(const Vec2s &keypoints,
                             const Vec3s &object_points,
                             Mat4 &T_camera_object) {
  assert(keypoints.size() == object_points.size());
  const int n = keypoints.size();
  Mat4 T;
  if (n < 6 || !initial_pose(*cam_geom, keypoints, object_points, T)) {
    return -1;
  }

  // The reprojection errors through the camera model, of all the keypoints,
  // linearized again about the result
  Vec7 pose = tf_vec(T);
  for (int round = 0; round < max_rounds; round++) {
    Vec6 dx = Vec6::Zero();
    ceres::Problem problem;
    for (int i = 0; i < n; i++) {
      const Vec3 &p = object_points[i];
      auto *f = new PnpResidual{*cam_geom, pose, p, keypoints[i]};
      problem.AddResidualBlock(f, nullptr, dx.data());
    }
    ceres::Solver::Options options;
    options.max_num_iterations = 50;
    options.linear_solver_type = ceres::DENSE_QR;
    options.logging_type = ceres::SILENT;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    if (summary.IsSolutionUsable() == false) {
      return -1;
    }
    Vec7 next;
    const auto type = ParamBlock::EXTRINSIC;
    ParamBlock::plus(type, pose.data(), dx.data(), next.data());
    pose = next;
    if (dx.norm() < 1e-10) {
      break;
    }
  }
  T_camera_object = tf(pose);
  return 0;
}

int SolvePnp::estimate_eigen(const Vec2s &keypoints,
                             const Vec3s &object_points,
                             Mat4 &T_camera_object) {
  assert(keypoints.size() == object_points.size());
  const int n = keypoints.size();
  Mat4 T;
  if (n < 6 || !initial_pose(*cam_geom, keypoints, object_points, T)) {
    return -1;
  }

  // The cost of a pose, the sum of the squared reprojection errors, and with
  // `H` and `g` its normal equations, J^T J and J^T r
  auto cost = [&](const Mat4 &T_x, Mat6 *H, Vec6 *g) {
    double c = 0.0;
    if (H) {
      H->setZero();
      g->setZero();
    }
    for (int i = 0; i < n; i++) {
      Vec2 r;
      Eigen::Matrix<double, 2, 6> J;
      const Vec3 &p = object_points[i];
      const Vec2 &z = keypoints[i];
      if (!reprojection(*cam_geom, T_x, p, z, r, H ? &J : nullptr)) {
        return std::numeric_limits<double>::infinity();
      }
      c += r.squaredNorm();
      if (H) {
        *H += J.transpose() * J;
        *g += J.transpose() * r;
      }
    }
    return c;
  };

  // Levenberg-Marquardt, a step taken if it lowers the cost, the damping
  // lowered then, raised else, until the step or the gradient is tiny
  Vec7 pose = tf_vec(T);
  double lambda = 1e-3;
  Mat6 H;
  Vec6 g;
  double c = cost(T, &H, &g);
  if (std::isfinite(c) == false) {
    return -1;
  }
  for (int iter = 0; iter < max_iters; iter++) {
    Mat6 A = H;
    A.diagonal() += lambda * H.diagonal();
    const Vec6 dx = A.ldlt().solve(-g);
    Vec7 next;
    const auto type = ParamBlock::EXTRINSIC;
    ParamBlock::plus(type, pose.data(), dx.data(), next.data());
    const double c_next = cost(tf(next), nullptr, nullptr);
    if (c_next < c) {
      pose = next;
      lambda = std::max(lambda / 10.0, 1e-12);
      c = cost(tf(pose), &H, &g);
      if (dx.norm() < 1e-12 || g.norm() < 1e-12) {
        break;
      }
    } else {
      lambda *= 10.0;
      if (lambda > 1e12) {
        break;
      }
    }
  }
  T_camera_object = tf(pose);
  return 0;
}

int SolvePnp::estimate(const CameraGeometry::Ptr &cam_geom,
                       const CalibTarget::Ptr &calib_target,
                       Mat4 &T_camera_target) {
  // Get calibration target measurements
  std::vector<int> point_ids;
  Vec2s keypoints;
  Vec3s object_points;
  calib_target->get_measurements(point_ids, keypoints, object_points);
  if (keypoints.size() < 10) {
    return -1;
  }

  // Estimate relative pose
  SolvePnp pnp{cam_geom};
  return pnp.estimate(keypoints, object_points, T_camera_target);
}

} // namespace cartesian
