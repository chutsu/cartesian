#include <gtest/gtest.h>

#include "core/Transform.hpp"
#include "lidar/LidarGeometry.hpp"

namespace cartesian {

TEST(LidarGeometry, construct) {
  // The extrinsic is the identity by default
  const LidarGeometry lidar{1};
  ASSERT_EQ(lidar.lidar_id, 1);
  ASSERT_NEAR((tf(lidar.extrinsic) - Mat4::Identity()).norm(), 0.0, 1e-12);

  const Mat4 T_C0L = tf(euler321(Vec3{0.1, -0.2, 0.3}), Vec3{0.1, 0.0, 0.2});
  const LidarGeometry other{0, tf_vec(T_C0L)};
  ASSERT_NEAR((tf(other.extrinsic) - T_C0L).norm(), 0.0, 1e-9);
}

TEST(LidarGeometry, set_extrinsic) {
  LidarGeometry lidar{0};
  const Mat4 T_C0L = tf(euler321(Vec3{0.0, 0.1, -0.4}), Vec3{-0.3, 0.2, 0.1});
  lidar.set_extrinsic(T_C0L);
  ASSERT_NEAR((tf(lidar.extrinsic) - T_C0L).norm(), 0.0, 1e-9);

  // A point of the LiDAR frame in the frame of camera 0
  const Vec3 p_L{1.0, 2.0, 3.0};
  const Vec3 p_C0 = tf_point(tf(lidar.extrinsic), p_L);
  ASSERT_NEAR((p_C0 - (tf_rot(T_C0L) * p_L + tf_trans(T_C0L))).norm(), 0, 1e-9);
}

} // namespace cartesian
