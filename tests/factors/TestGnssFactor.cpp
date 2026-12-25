#include <cmath>

#include <gtest/gtest.h>

#include "core/DataType.hpp"
#include "core/Geometry.hpp"
#include "core/Transform.hpp"
#include "factors/GnssFactor.hpp"

namespace cartesian {

static Vec7 setup_pose() {
  return tf_vec(tf(euler321(Vec3{0.3, -0.2, 0.7}), Vec3{1.0, 2.0, 3.0}));
}

/** Pose with only a yaw, at the origin */
static Vec7 yaw_pose(const double yaw) {
  return tf_vec(tf(euler321(Vec3{0.0, 0.0, yaw}), Vec3::Zero()));
}

/** Antenna position at the lever arm `r_BA` in the world frame */
static Vec3 antenna(const Vec7 &pose, const Vec3 &r_BA) {
  const Mat4 T_WB = tf(pose.data());
  return tf_trans(T_WB) + tf_rot(T_WB) * r_BA;
}

/** Heading of the baseline `b_B` in the world frame */
static double heading(const Vec7 &pose, const Vec3 &b_B) {
  const Vec3 d = tf_rot(tf(pose.data())) * b_B;
  return std::atan2(d.y(), d.x());
}

/** Evaluate the residual of the factor */
static bool eval(const GnssFactor::Ptr &factor, VecX &r) {
  const auto ptrs = factor->get_param_ptrs();
  r = VecX::Zero(factor->num_residuals);
  return factor->eval(ptrs.data(), r.data(), nullptr);
}

TEST(GnssFactor, sizes_without_heading) {
  Vec7 pose = setup_pose();
  Vec3 r_BA = Vec3::Zero();
  const Vec3 z_W{1, 2, 3};
  const auto factor = GnssFactor::create(pose.data(), r_BA.data(), z_W);
  ASSERT_FALSE(factor->z_h.has_value());
  ASSERT_EQ(factor->num_residuals, 3);
  ASSERT_EQ(factor->get_num_params(), 2);
  ASSERT_EQ(factor->get_param_sizes()[0], 7);
  ASSERT_EQ(factor->get_param_sizes()[1], 3);
}

TEST(GnssFactor, zero_residual_without_heading) {
  Vec7 pose = setup_pose();
  Vec3 r_BA{0.2, -0.1, 0.4};
  const Vec3 z_W = antenna(pose, r_BA);
  const auto factor = GnssFactor::create(pose.data(), r_BA.data(), z_W);
  VecX r;
  ASSERT_TRUE(eval(factor, r));
  ASSERT_LT(r.norm(), 1e-12);
}

TEST(GnssFactor, residual_is_weighted_without_heading) {
  Vec7 pose = setup_pose();
  Vec3 r_BA = Vec3::Zero();
  const Vec3 z_W = antenna(pose, r_BA) + Vec3{0.5, 0.0, 0.0};
  const Mat3 covar = Vec3{0.25, 1.0, 1.0}.asDiagonal();
  const auto factor = GnssFactor::create(pose.data(), r_BA.data(), z_W, covar);
  VecX r;
  ASSERT_TRUE(eval(factor, r));
  // The error of -0.5 m in x with a std of 0.5 m is 1 sigma
  ASSERT_NEAR(r(0), -1.0, 1e-9);
}

TEST(GnssFactor, vertical_baseline_without_heading_succeeds) {
  // The baseline is not used without a heading, the default x axis points up
  Vec7 pose = tf_vec(tf(euler321(Vec3{0.0, -M_PI / 2.0, 0.0}), Vec3::Zero()));
  Vec3 r_BA = Vec3::Zero();
  const auto factor = GnssFactor::create(pose.data(), r_BA.data(), r_BA);
  VecX r;
  ASSERT_TRUE(eval(factor, r));
}

TEST(GnssFactor, jacobian_without_heading) {
  Vec7 pose = setup_pose();
  Vec3 r_BA{0.2, -0.1, 0.4};
  const Vec3 z_W{1.3, 1.8, 3.4};
  const Mat3 covar = Vec3{0.5, 1.0, 2.0}.asDiagonal();
  const auto factor = GnssFactor::create(pose.data(), r_BA.data(), z_W, covar);
  ASSERT_TRUE(factor->check_jacobian(0, "J_pose", 1e-8, 1e-4));
  ASSERT_TRUE(factor->check_jacobian(1, "J_arm", 1e-8, 1e-4));
}

TEST(GnssFactor, sizes) {
  Vec7 pose = setup_pose();
  Vec3 r_BA = Vec3::Zero();
  Vec3 b_B{1.0, 0.0, 0.0};
  const Vec3 z_W{1, 2, 3};
  double *T_WB = pose.data();
  double *arm = r_BA.data();
  double *base = b_B.data();
  const auto factor = GnssFactor::create(T_WB, arm, base, z_W, 0.5);
  ASSERT_TRUE(factor->z_h.has_value());
  ASSERT_EQ(factor->num_residuals, 4);
  ASSERT_EQ(factor->get_num_params(), 3);
  ASSERT_EQ(factor->get_param_sizes()[0], 7);
  ASSERT_EQ(factor->get_param_sizes()[1], 3);
  ASSERT_EQ(factor->get_param_sizes()[2], 3);
}

TEST(GnssFactor, zero_residual) {
  Vec7 pose = setup_pose();
  Vec3 r_BA{0.2, -0.1, 0.4};
  Vec3 b_B{0.8, 0.3, -0.1};
  const Vec3 z_W = antenna(pose, r_BA);
  const double z_h = heading(pose, b_B);
  double *T_WB = pose.data();
  double *arm = r_BA.data();
  double *base = b_B.data();
  const auto factor = GnssFactor::create(T_WB, arm, base, z_W, z_h);
  VecX r;
  ASSERT_TRUE(eval(factor, r));
  ASSERT_LT(r.norm(), 1e-12);
}

TEST(GnssFactor, heading_of_yaw_only_pose) {
  // The body x axis of a pose with a yaw of 0.7 rad points at a heading of 0.7
  Vec7 pose = yaw_pose(0.7);
  Vec3 r_BA = Vec3::Zero();
  Vec3 b_B{1.0, 0.0, 0.0};
  double *T_WB = pose.data();
  double *arm = r_BA.data();
  double *base = b_B.data();
  const auto factor = GnssFactor::create(T_WB, arm, base, r_BA, 0.5);
  VecX r;
  ASSERT_TRUE(eval(factor, r));
  ASSERT_NEAR(r(3), 0.2, 1e-12);
}

TEST(GnssFactor, heading_ignores_baseline_length) {
  Vec7 pose = setup_pose();
  Vec3 r_BA = Vec3::Zero();
  Vec3 b_B{0.8, 0.3, -0.1};
  Vec3 b_B_long = 5.0 * b_B;
  double *T_WB = pose.data();
  double *arm = r_BA.data();
  const auto f = GnssFactor::create(T_WB, arm, b_B.data(), r_BA, 0.5);
  const auto f_long = GnssFactor::create(T_WB, arm, b_B_long.data(), r_BA, 0.5);
  VecX r;
  VecX r_long;
  ASSERT_TRUE(eval(f, r));
  ASSERT_TRUE(eval(f_long, r_long));
  ASSERT_NEAR(r(3), r_long(3), 1e-12);
}

TEST(GnssFactor, residual_is_weighted) {
  Vec7 pose = yaw_pose(0.7);
  Vec3 r_BA = Vec3::Zero();
  Vec3 b_B{1.0, 0.0, 0.0};
  const Vec3 z_W = antenna(pose, r_BA) + Vec3{0.5, 0.0, 0.0};
  const Mat4 covar = Vec4{0.25, 1.0, 1.0, 0.01}.asDiagonal();
  double *T_WB = pose.data();
  double *arm = r_BA.data();
  double *base = b_B.data();
  const auto factor = GnssFactor::create(T_WB, arm, base, z_W, 0.6, covar);
  VecX r;
  ASSERT_TRUE(eval(factor, r));
  // The error of -0.5 m in x with a std of 0.5 m is 1 sigma
  ASSERT_NEAR(r(0), -1.0, 1e-9);
  // The error of 0.1 rad in heading with a std of 0.1 rad is 1 sigma
  ASSERT_NEAR(r(3), 1.0, 1e-9);
}

TEST(GnssFactor, residual_wraps_around_pi) {
  // Heading of 3.1 rad measured as -3.1 rad is a 0.083 rad error, not 6.2 rad
  Vec7 pose = yaw_pose(3.1);
  Vec3 r_BA = Vec3::Zero();
  Vec3 b_B{1.0, 0.0, 0.0};
  double *T_WB = pose.data();
  double *arm = r_BA.data();
  double *base = b_B.data();
  const auto factor = GnssFactor::create(T_WB, arm, base, r_BA, -3.1);
  VecX r;
  ASSERT_TRUE(eval(factor, r));
  ASSERT_NEAR(r(3), wrap_pi(6.2), 1e-9);
  ASSERT_LT(std::abs(r(3)), 0.1);
}

TEST(GnssFactor, jacobian_structure) {
  Vec7 pose = setup_pose();
  Vec3 r_BA{0.2, -0.1, 0.4};
  Vec3 b_B{0.8, 0.3, -0.1};
  double *T_WB = pose.data();
  double *arm = r_BA.data();
  double *base = b_B.data();
  const auto factor = GnssFactor::create(T_WB, arm, base, r_BA, 0.5);
  const auto ptrs = factor->get_param_ptrs();
  Vec4 r;
  Eigen::Matrix<double, 4, 6, Eigen::RowMajor> J_pose;
  Eigen::Matrix<double, 4, 3, Eigen::RowMajor> J_arm;
  Eigen::Matrix<double, 4, 3, Eigen::RowMajor> J_base;
  double *jacs[3] = {J_pose.data(), J_arm.data(), J_base.data()};
  ASSERT_TRUE(factor->eval(ptrs.data(), r.data(), jacs));

  // The heading depends on the rotation and the baseline only
  const Vec3 dh_dr = J_pose.block<1, 3>(3, 0).transpose();
  const Vec3 dh_dalpha = J_pose.block<1, 3>(3, 3).transpose();
  const Vec3 dh_darm = J_arm.row(3).transpose();
  const Vec3 dh_dbase = J_base.row(3).transpose();
  ASSERT_NEAR(dh_dr.norm(), 0.0, 1e-12);
  ASSERT_NEAR(dh_darm.norm(), 0.0, 1e-12);
  ASSERT_GT(dh_dalpha.norm(), 1e-3);
  ASSERT_GT(dh_dbase.norm(), 1e-3);

  // The position does not depend on the baseline
  ASSERT_NEAR(J_base.topRows<3>().norm(), 0.0, 1e-12);
}

TEST(GnssFactor, vertical_baseline_fails) {
  Vec7 pose = tf_vec(tf(Mat3::Identity(), Vec3::Zero()));
  Vec3 r_BA = Vec3::Zero();
  Vec3 b_B{0.0, 0.0, 1.0};
  double *T_WB = pose.data();
  double *arm = r_BA.data();
  double *base = b_B.data();
  const auto factor = GnssFactor::create(T_WB, arm, base, r_BA, 0.0);
  VecX r;
  ASSERT_FALSE(eval(factor, r));
}

TEST(GnssFactor, jacobian) {
  Vec7 pose = setup_pose();
  Vec3 r_BA{0.2, -0.1, 0.4};
  Vec3 b_B{0.8, 0.3, -0.1};
  const Vec3 z_W{1.3, 1.8, 3.4};
  Mat4 covar = Vec4{0.5, 1.0, 2.0, 0.05}.asDiagonal();
  covar(0, 1) = covar(1, 0) = 0.1;
  double *T_WB = pose.data();
  double *arm = r_BA.data();
  double *base = b_B.data();
  const auto factor = GnssFactor::create(T_WB, arm, base, z_W, 0.4, covar);
  ASSERT_TRUE(factor->check_jacobian(0, "J_pose", 1e-8, 1e-4));
  ASSERT_TRUE(factor->check_jacobian(1, "J_arm", 1e-8, 1e-4));
  ASSERT_TRUE(factor->check_jacobian(2, "J_baseline", 1e-8, 1e-4));
}

TEST(GnssFactor, jacobian_of_x_axis_baseline) {
  Vec7 pose = setup_pose();
  Vec3 r_BA{0.2, -0.1, 0.4};
  Vec3 b_B{1.0, 0.0, 0.0};
  const Vec3 z_W{1, 2, 3};
  double *T_WB = pose.data();
  double *arm = r_BA.data();
  double *base = b_B.data();
  const auto factor = GnssFactor::create(T_WB, arm, base, z_W, -0.2);
  ASSERT_TRUE(factor->check_jacobian(0, "J_pose", 1e-8, 1e-4));
  ASSERT_TRUE(factor->check_jacobian(1, "J_arm", 1e-8, 1e-4));
  ASSERT_TRUE(factor->check_jacobian(2, "J_baseline", 1e-8, 1e-4));
}

} // namespace cartesian
