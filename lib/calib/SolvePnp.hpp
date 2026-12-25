#pragma once
#include <ceres/ceres.h>

#include "../camera/CameraGeometry.hpp"
#include "../core/DataType.hpp"

#include "CalibTarget.hpp"

namespace cartesian {

/**
 * Pose of a camera relative to a calibration target, from the target points and
 * their keypoints, with OpenCV's solvePnP on the undistorted keypoints.
 *
 *     SolvePnp pnp{camera};
 *     Mat4 T_CT;
 *     if (pnp.estimate(keypoints, object_points, T_CT) == 0) {
 *       ...
 *     }
 */
struct SolvePnp {
  const CameraGeometry *cam_geom = nullptr;

  /** Constructors */
  SolvePnp(const CameraGeometry::Ptr &cam_geom);
  SolvePnp(const CameraGeometry &cam_geom);

  /** Estimate relative pose */
  int estimate(const Vec2s &keypoints,
               const Vec3s &object_points,
               Mat4 &T_camera_object);

  /** Estimate relative pose */
  static int estimate(const CameraGeometry::Ptr &cam_geom,
                      const CalibTarget::Ptr &calib_target,
                      Mat4 &T_camera_target);
};

} // namespace cartesian
