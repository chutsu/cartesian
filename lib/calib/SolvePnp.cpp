#include "SolvePnp.hpp"

#include <opencv2/core/eigen.hpp>
#include <opencv2/geometry.hpp>

#include "../camera/CameraGeometry.hpp"
#include "../camera/CameraModel.hpp"
#include "../core/Geometry.hpp"
#include "../core/Transform.hpp"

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
