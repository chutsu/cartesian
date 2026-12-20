#include <gtest/gtest.h>

#include "core/Core.hpp"
#include "factors/BetweenFactor.hpp"

namespace cartesian {

static Vec7 pose_i() {
  return tf_vec(tf(euler321(Vec3{0.3, -0.2, 0.7}), Vec3{1.0, 2.0, 3.0}));
}

static Vec7 pose_j() {
  return tf_vec(tf(euler321(Vec3{0.5, 0.1, 1.0}), Vec3{1.5, 2.2, 2.7}));
}

static Mat4 relative_pose(const Vec7 &i, const Vec7 &j) {
  return tf(i.data()).inverse() * tf(j.data());
}

TEST(BetweenFactor, sizes) {
  Vec7 i = pose_i();
  Vec7 j = pose_j();
  const auto factor = BetweenFactor::create(i.data(),
                                            j.data(),
                                            relative_pose(i, j),
                                            Mat6::Identity());
  ASSERT_EQ(factor->num_residuals(), 6);
  ASSERT_EQ(factor->get_num_params(), 2);
}

TEST(BetweenFactor, zero_residual) {
  Vec7 i = pose_i();
  Vec7 j = pose_j();
  const auto factor = BetweenFactor::create(i.data(),
                                            j.data(),
                                            relative_pose(i, j),
                                            Mat6::Identity());
  const auto ptrs = factor->get_param_ptrs();
  Vec6 r;
  ASSERT_TRUE(factor->eval(ptrs.data(), r.data(), nullptr));
  ASSERT_LT(r.norm(), 1e-9);
}

TEST(BetweenFactor, residual_is_the_relative_error) {
  Vec7 i = pose_i();
  Vec7 j = pose_j();

  // Measurement off by 0.1 m in x and 0.05 rad about z, in the frame of i
  const Mat4 T_err = tf(euler321(Vec3{0.0, 0.0, 0.05}), Vec3{0.1, 0.0, 0.0});
  const Mat4 T_ij = relative_pose(i, j) * T_err.inverse();

  const auto factor =
      BetweenFactor::create(i.data(), j.data(), T_ij, Mat6::Identity());
  const auto ptrs = factor->get_param_ptrs();
  Vec6 r;
  ASSERT_TRUE(factor->eval(ptrs.data(), r.data(), nullptr));
  ASSERT_NEAR(r.tail<1>()(0), 0.05, 1e-6);
  ASSERT_GT(r.head<3>().norm(), 0.05);
}

TEST(BetweenFactor, jacobians) {
  Vec7 i = pose_i();
  Vec7 j = pose_j();

  // A measurement that is not consistent with the poses
  const Mat4 T_err =
      tf(euler321(Vec3{0.02, -0.03, 0.05}), Vec3{0.1, 0.0, 0.05});
  const Mat4 T_ij = relative_pose(i, j) * T_err;
  Mat6 covar = Mat6::Identity();
  covar.topLeftCorner<3, 3>() *= 0.04;
  covar.bottomRightCorner<3, 3>() *= 0.01;

  const auto factor = BetweenFactor::create(i.data(), j.data(), T_ij, covar);
  ASSERT_TRUE(factor->check_jacobian(0, "J_pose_i", 1e-8, 1e-4));
  ASSERT_TRUE(factor->check_jacobian(1, "J_pose_j", 1e-8, 1e-4));
}

} // namespace cartesian
