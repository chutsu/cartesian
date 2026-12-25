#pragma once

#include <memory>

#include "../core/DataType.hpp"
#include "../core/Transform.hpp"

namespace cartesian {

/**
 * A LiDAR and its extrinsic, the pose of the LiDAR, x y z qx qy qz qw.
 *
 *     auto lidar = std::make_shared<LidarGeometry>(0, tf_vec(pose));
 *     const Vec3 p = tf_point(tf(lidar->extrinsic), p_L);
 *     lidar->set_extrinsic(new_pose);
 */
struct LidarGeometry {
  using Ptr = std::shared_ptr<LidarGeometry>;

  int lidar_id;   ///< LiDAR id
  Vec7 extrinsic; ///< Pose of the LiDAR (x y z qx qy qz qw)

  /** LiDAR `lidar_id` with the pose `extrinsic`, identity by default */
  LidarGeometry(const int lidar_id, const Vec7 &extrinsic = tf_vec());

  /** Set the extrinsic from the transform `pose` */
  void set_extrinsic(const Mat4 &pose);
};

} // namespace cartesian
