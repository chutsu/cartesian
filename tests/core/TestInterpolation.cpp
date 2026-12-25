#include <deque>

#include <gtest/gtest.h>

#include "core/Interpolation.hpp"
#include "core/Transform.hpp"

namespace cartesian {

TEST(Interpolation, lerp) {
  ASSERT_DOUBLE_EQ(lerp(2.0, 4.0, 0.25), 2.5);
  const Vec3 a{0.0, 0.0, 0.0};
  const Vec3 b{2.0, 4.0, -2.0};
  ASSERT_NEAR((lerp(a, b, 0.5) - Vec3{1.0, 2.0, -1.0}).norm(), 0.0, 1e-12);
}

TEST(Interpolation, slerp) {
  const Quat q0 = euler2quat(Vec3{0.0, 0.0, 0.2});
  const Quat q1 = euler2quat(Vec3{0.0, 0.0, 0.6});
  ASSERT_NEAR(slerp(q0, q1, 0.0).angularDistance(q0), 0.0, 1e-9);
  ASSERT_NEAR(slerp(q0, q1, 1.0).angularDistance(q1), 0.0, 1e-9);
  const Quat expected = euler2quat(Vec3{0.0, 0.0, 0.4});
  ASSERT_NEAR(slerp(q0, q1, 0.5).angularDistance(expected), 0.0, 1e-9);
}

TEST(Interpolation, interp_pose) {
  const Mat4 p0 = tf(rotz(0.2), Vec3{0.0, 0.0, 0.0});
  const Mat4 p1 = tf(rotz(0.6), Vec3{2.0, 0.0, 0.0});
  ASSERT_NEAR((interp_pose(p0, p1, 0.0) - p0).norm(), 0.0, 1e-9);
  ASSERT_NEAR((interp_pose(p0, p1, 1.0) - p1).norm(), 0.0, 1e-9);
  ASSERT_NEAR((lerp_pose(0, p0, 10, p1, 0) - p0).norm(), 0.0, 1e-9);
}

TEST(Interpolation, interp_pose_midpoint) {
  const Mat4 p0 = tf(rotz(0.2), Vec3{0.0, 0.0, 0.0});
  const Mat4 p1 = tf(rotz(0.6), Vec3{2.0, 0.0, 0.0});
  const Mat4 expected = tf(rotz(0.4), Vec3{1.0, 0.0, 0.0});
  ASSERT_NEAR((interp_pose(p0, p1, 0.5) - expected).norm(), 0.0, 1e-9);
  ASSERT_NEAR((lerp_pose(0, p0, 10, p1, 5) - expected).norm(), 0.0, 1e-9);
}

TEST(Interpolation, lerp_timestamps) {
  // The timestamps of t1 within the range of t0
  const std::deque<timestamp_t> t0{0, 10, 20, 30};
  const std::deque<timestamp_t> t1{5, 15, 25, 35};
  const auto ts = lerp_timestamps(t0, t1);
  ASSERT_FALSE(ts.empty());
  for (const auto t : ts) {
    ASSERT_GE(t, t0.front());
    ASSERT_LE(t, t0.back());
  }
}

} // namespace cartesian
