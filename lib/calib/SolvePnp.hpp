#pragma once
#include <ceres/ceres.h>

#include "../camera/CameraGeometry.hpp"
#include "../core/DataType.hpp"

#include "CalibTarget.hpp"

namespace cartesian {

/**
 * Pose of a camera relative to a calibration target, from the target points and
 * their keypoints, with one of two methods:
 *
 * - `OPENCV`: OpenCV's solvePnP on the keypoints undistorted to a pinhole
 *   camera, the ones more than 85 degrees off the optical axis left out
 * - `CERES`: the reprojection errors through the camera model itself, all the
 *   keypoints, minimized with Ceres from the pose of the homography of the
 *   points of a planar target to the rays of their keypoints
 * - `EIGEN`: the same errors from the same pose, minimized with a
 *   Levenberg-Marquardt of its own, of the 6 x 6 normal equations
 *
 *     SolvePnp pnp{camera};
 *     pnp.method = SolvePnp::Method::EIGEN; // Or CERES, else OpenCV
 *     Mat4 T_CT;
 *     if (pnp.estimate(keypoints, object_points, T_CT) == 0) {
 *       ...
 *     }
 */
struct SolvePnp {
  /** The method of `estimate` */
  enum class Method {
    OPENCV, ///< OpenCV's solvePnP, of the undistorted keypoints
    CERES,  ///< Ceres, of the reprojection errors of the camera model
    EIGEN,  ///< Levenberg-Marquardt with Eigen, of the same errors
  };

  const CameraGeometry *cam_geom = nullptr;
  Method method = Method::OPENCV; ///< The method
  int max_rounds = 3;             ///< Linearizations of the Ceres method
  int max_iters = 50;             ///< Iterations of the Eigen method

  /** Constructors */
  SolvePnp(const CameraGeometry::Ptr &cam_geom);
  SolvePnp(const CameraGeometry &cam_geom);

  /**
   * Estimate the pose `T_camera_object` of the object points, of the target
   * frame, from their `keypoints`, with `method`. -1 if it fails, e.g. with
   * fewer than 6 points, or with `CERES` and `EIGEN` for points not on a
   * plane z = 0.
   */
  int estimate(const Vec2s &keypoints,
               const Vec3s &object_points,
               Mat4 &T_camera_object);

  /** Estimate with OpenCV, see `Method::OPENCV` */
  int estimate_opencv(const Vec2s &keypoints,
                      const Vec3s &object_points,
                      Mat4 &T_camera_object);

  /** Estimate with Ceres, see `Method::CERES` */
  int estimate_ceres(const Vec2s &keypoints,
                     const Vec3s &object_points,
                     Mat4 &T_camera_object);

  /** Estimate with Levenberg-Marquardt of Eigen, see `Method::EIGEN` */
  int estimate_eigen(const Vec2s &keypoints,
                     const Vec3s &object_points,
                     Mat4 &T_camera_object);

  /** Estimate relative pose */
  static int estimate(const CameraGeometry::Ptr &cam_geom,
                      const CalibTarget::Ptr &calib_target,
                      Mat4 &T_camera_target);
};

} // namespace cartesian
