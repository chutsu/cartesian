#pragma once
#include <ceres/ceres.h>

#include "../camera/CameraGeometry.hpp"
#include "../core/DataType.hpp"

#include "CalibTarget.hpp"

namespace cartesian {

/** SolvePnp */
struct SolvePnp {
  const CameraGeometry *cam_geom = nullptr;

  /** Constructors / Destructors */
  SolvePnp() = delete;
  SolvePnp(const CameraGeometry::Ptr &cam_geom);
  SolvePnp(const CameraGeometry &cam_geom);
  virtual ~SolvePnp() = default;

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
