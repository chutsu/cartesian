#pragma once

#include <memory>

#include "../core/DataType.hpp"
#include "../core/Transform.hpp"

namespace cartesian {

/**
 * A LiDAR and its extrinsic, the pose T_C0L of the LiDAR in the frame of
 * camera 0, x y z qx qy qz qw, like the extrinsics of the cameras and IMUs.
 *
 *     auto lidar = std::make_shared<LidarGeometry>(0, tf_vec(T_C0L));
 *     const Vec3 p_C0 = tf_point(tf(lidar->extrinsic), p_L);
 *     lidar->set_extrinsic(T_C0L_new);
 */
struct LidarGeometry {
  using Ptr = std::shared_ptr<LidarGeometry>;

  int lidar_id;   ///< LiDAR id
  Vec7 extrinsic; ///< Pose T_C0L (x y z qx qy qz qw)

  /** LiDAR `lidar_id` with the pose `extrinsic`, identity by default */
  LidarGeometry(const int lidar_id, const Vec7 &extrinsic = tf_vec());

  /** Set the extrinsic from the transform T_C0L */
  void set_extrinsic(const Mat4 &T_C0L);
};

} // namespace cartesian
