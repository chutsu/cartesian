#include <gtest/gtest.h>

#include "core/DataType.hpp"
#include "core/Transform.hpp"
#include "factors/GnssFactor.hpp"

namespace cartesian {

static Vec7 setup_pose() {
  return tf_vec(tf(euler321(Vec3{0.3, -0.2, 0.7}), Vec3{1.0, 2.0, 3.0}));
}

TEST(GnssFactor, sizes) {
  Vec7 pose = setup_pose();
  const auto factor = GnssFactor::create(pose.data(), Vec3{1.0, 2.0, 3.0});
  ASSERT_EQ(factor->num_residuals(), 3);
  ASSERT_EQ(factor->get_num_params(), 1);
  ASSERT_EQ(factor->get_param_sizes()[0], 7);
}

TEST(GnssFactor, zero_residual_with_lever_arm) {
  Vec7 pose = setup_pose();
  const Vec3 r_BA{0.2, -0.1, 0.4};
  const Mat4 T_WB = tf(pose.data());
  const Vec3 z_W = tf_trans(T_WB) + tf_rot(T_WB) * r_BA;

  const auto factor = GnssFactor::create(pose.data(), z_W, r_BA);
  const auto ptrs = factor->get_param_ptrs();
  Vec3 r;
  ASSERT_TRUE(factor->eval(ptrs.data(), r.data(), nullptr));
  ASSERT_LT(r.norm(), 1e-12);
}

TEST(GnssFactor, residual_is_weighted) {
  Vec7 pose = setup_pose();
  const Vec3 z_W = tf_trans(tf(pose.data())) + Vec3{0.5, 0.0, 0.0};
  const Mat3 covar = Vec3{0.25, 1.0, 1.0}.asDiagonal();
  const auto factor = GnssFactor::create(pose.data(), z_W, Vec3::Zero(), covar);
  const auto ptrs = factor->get_param_ptrs();
  Vec3 r;
  ASSERT_TRUE(factor->eval(ptrs.data(), r.data(), nullptr));
  // The error of -0.5 m in x with a std of 0.5 m is 1 sigma
  ASSERT_NEAR(r(0), -1.0, 1e-9);
}

TEST(GnssFactor, jacobian) {
  Vec7 pose = setup_pose();
  const Vec3 z_W{1.3, 1.8, 3.4};
  const Vec3 r_BA{0.2, -0.1, 0.4};
  const Mat3 covar = Vec3{0.5, 1.0, 2.0}.asDiagonal();
  const auto factor = GnssFactor::create(pose.data(), z_W, r_BA, covar);
  ASSERT_TRUE(factor->check_jacobian(0, "J_pose", 1e-8, 1e-4));
}

} // namespace cartesian
