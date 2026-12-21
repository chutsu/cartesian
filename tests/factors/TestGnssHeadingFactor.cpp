#include <cmath>

#include <gtest/gtest.h>

#include "core/DataType.hpp"
#include "core/Geometry.hpp"
#include "core/Transform.hpp"
#include "factors/GnssHeadingFactor.hpp"

namespace cartesian {

static Vec7 setup_pose() {
  return tf_vec(tf(euler321(Vec3{0.3, -0.2, 0.7}), Vec3{1.0, 2.0, 3.0}));
}

/** Heading of the baseline `b_B` in the world frame */
static double heading(const Vec7 &pose, const Vec3 &b_B) {
  const Vec3 d = tf_rot(tf(pose.data())) * b_B;
  return std::atan2(d.y(), d.x());
}

TEST(GnssHeadingFactor, sizes) {
  Vec7 pose = setup_pose();
  const auto factor = GnssHeadingFactor::create(pose.data(), 0.5);
  ASSERT_EQ(factor->num_residuals(), 1);
  ASSERT_EQ(factor->get_num_params(), 1);
  ASSERT_EQ(factor->get_param_sizes()[0], 7);
}

TEST(GnssHeadingFactor, zero_residual) {
  Vec7 pose = setup_pose();
  const Vec3 b_B{0.8, 0.3, -0.1};
  const double z = heading(pose, b_B);
  const auto factor = GnssHeadingFactor::create(pose.data(), z, b_B);
  const auto ptrs = factor->get_param_ptrs();
  double r;
  ASSERT_TRUE(factor->eval(ptrs.data(), &r, nullptr));
  ASSERT_NEAR(r, 0.0, 1e-12);
}

TEST(GnssHeadingFactor, heading_of_yaw_only_pose) {
  // The body x axis of a pose with a yaw of 0.7 rad points at a heading of 0.7
  Vec7 pose = tf_vec(tf(euler321(Vec3{0.0, 0.0, 0.7}), Vec3::Zero()));
  const auto factor = GnssHeadingFactor::create(pose.data(), 0.5);
  const auto ptrs = factor->get_param_ptrs();
  double r;
  ASSERT_TRUE(factor->eval(ptrs.data(), &r, nullptr));
  ASSERT_NEAR(r, 0.2, 1e-12);
}

TEST(GnssHeadingFactor, residual_is_weighted) {
  Vec7 pose = tf_vec(tf(euler321(Vec3{0.0, 0.0, 0.7}), Vec3::Zero()));
  const double sigma = 0.1;
  const Vec3 b_B{1.0, 0.0, 0.0};
  const double var = sigma * sigma;
  const auto factor = GnssHeadingFactor::create(pose.data(), 0.6, b_B, var);
  const auto ptrs = factor->get_param_ptrs();
  double r;
  ASSERT_TRUE(factor->eval(ptrs.data(), &r, nullptr));
  ASSERT_NEAR(r, 1.0, 1e-9); // 0.1 rad error with a std of 0.1 rad is 1 sigma
}

TEST(GnssHeadingFactor, residual_wraps_around_pi) {
  // Heading of 3.1 rad measured as -3.1 rad is a 0.083 rad error, not 6.2 rad
  Vec7 pose = tf_vec(tf(euler321(Vec3{0.0, 0.0, 3.1}), Vec3::Zero()));
  const auto factor = GnssHeadingFactor::create(pose.data(), -3.1);
  const auto ptrs = factor->get_param_ptrs();
  double r;
  ASSERT_TRUE(factor->eval(ptrs.data(), &r, nullptr));
  ASSERT_NEAR(r, wrap_pi(6.2), 1e-9);
  ASSERT_LT(std::abs(r), 0.1);
}

TEST(GnssHeadingFactor, translation_jacobian_is_zero) {
  Vec7 pose = setup_pose();
  const auto factor = GnssHeadingFactor::create(pose.data(), 0.5);
  const auto ptrs = factor->get_param_ptrs();
  double r;
  Eigen::Matrix<double, 1, 6, Eigen::RowMajor> J;
  double *jacs[1] = {J.data()};
  ASSERT_TRUE(factor->eval(ptrs.data(), &r, jacs));
  ASSERT_NEAR(J.leftCols<3>().norm(), 0.0, 1e-12);
  ASSERT_GT(J.rightCols<3>().norm(), 1e-3);
}

TEST(GnssHeadingFactor, vertical_baseline_fails) {
  Vec7 pose = tf_vec(tf(Mat3::Identity(), Vec3::Zero()));
  const Vec3 b_B{0.0, 0.0, 1.0};
  const auto factor = GnssHeadingFactor::create(pose.data(), 0.0, b_B);

  const auto ptrs = factor->get_param_ptrs();
  double r;
  ASSERT_FALSE(factor->eval(ptrs.data(), &r, nullptr));
}

TEST(GnssHeadingFactor, jacobian) {
  Vec7 pose = setup_pose();
  const Vec3 b_B{0.8, 0.3, -0.1};
  const auto factor = GnssHeadingFactor::create(pose.data(), 0.4, b_B, 0.05);
  ASSERT_TRUE(factor->check_jacobian(0, "J_pose", 1e-8, 1e-4));
}

TEST(GnssHeadingFactor, jacobian_of_default_baseline) {
  Vec7 pose = setup_pose();
  const auto factor = GnssHeadingFactor::create(pose.data(), -0.2);
  ASSERT_TRUE(factor->check_jacobian(0, "J_pose", 1e-8, 1e-4));
}

} // namespace cartesian
