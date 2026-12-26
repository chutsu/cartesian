#pragma once

#include <memory>

#include "../core/DataType.hpp"
#include "../core/Transform.hpp"

namespace cartesian {

/**
 * A LiDAR, its extrinsic, the pose of the LiDAR, x y z qx qy qz qw, and the
 * scale of its ranges, relative to the frame of the extrinsic: a point p_L
 * of the LiDAR is at `scale * p_L` there. 1 if the LiDAR and the frame
 * agree, e.g. it absorbs a calibration target printed at the wrong scale.
 *
 *     auto lidar = std::make_shared<LidarGeometry>(0, tf_vec(pose));
 *     const Vec3 p = tf_point(tf(lidar->extrinsic), p_L);
 *     lidar->set_extrinsic(new_pose);
 */
struct LidarGeometry {
  using Ptr = std::shared_ptr<LidarGeometry>;

  int lidar_id;       ///< LiDAR id
  Vec7 extrinsic;     ///< Pose of the LiDAR (x y z qx qy qz qw)
  double scale = 1.0; ///< Scale of the ranges

  /** LiDAR `lidar_id` with the pose `extrinsic`, identity by default */
  LidarGeometry(const int lidar_id, const Vec7 &extrinsic = tf_vec());

  /** Set the extrinsic from the transform `pose` */
  void set_extrinsic(const Mat4 &pose);
};

} // namespace cartesian
