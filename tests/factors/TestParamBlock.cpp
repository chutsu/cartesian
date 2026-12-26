#include <gtest/gtest.h>

#include "ceres/PoseManifold.hpp"
#include "core/DataType.hpp"
#include "core/Transform.hpp"
#include "factors/ParamBlock.hpp"

namespace cartesian {

static Vec7 setup_pose(const Vec3 &euler, const Vec3 &r) {
  return tf_vec(tf(euler321(euler), r));
}

// Same rotation, the other sign of the quaternion
static bool same_pose(const Vec7 &a, const Vec7 &b, const double tol = 1e-9) {
  const Quat qa{a(6), a(3), a(4), a(5)};
  const Quat qb{b(6), b(3), b(4), b(5)};
  const bool same_r = (a.head<3>() - b.head<3>()).norm() < tol;
  return same_r && qa.angularDistance(qb) < tol;
}

TEST(ParamBlock, pose_plus_minus) {
  const Vec7 x = setup_pose(Vec3{0.3, -0.2, 0.7}, Vec3{1.0, 2.0, 3.0});
  const Vec6 delta = (Vec6() << 0.1, -0.2, 0.3, 0.05, -0.1, 0.2).finished();

  // minus(plus(x, d), x) = d
  Vec7 y;
  ParamBlock::plus(ParamBlock::POSE, x.data(), delta.data(), y.data());
  Vec6 d;
  ParamBlock::minus(ParamBlock::POSE, y.data(), x.data(), d.data());
  ASSERT_TRUE(d.isApprox(delta, 1e-9));

  // plus(x, minus(y, x)) = y
  Vec7 y2;
  ParamBlock::plus(ParamBlock::POSE, x.data(), d.data(), y2.data());
  ASSERT_TRUE(same_pose(y, y2));
}

TEST(ParamBlock, pose_plus_in_place) {
  const Vec7 x = setup_pose(Vec3{0.3, -0.2, 0.7}, Vec3{1.0, 2.0, 3.0});
  const Vec6 delta = (Vec6() << 0.1, -0.2, 0.3, 0.05, -0.1, 0.2).finished();

  Vec7 y;
  ParamBlock::plus(ParamBlock::POSE, x.data(), delta.data(), y.data());
  Vec7 z = x;
  ParamBlock::plus(ParamBlock::POSE, z.data(), delta.data(), z.data());
  ASSERT_TRUE(z.isApprox(y, 1e-12));
}

TEST(ParamBlock, pose_minus_large_rotation) {
  // A rotation of more than 90 deg, w of the relative quaternion is negative
  // for one of the two signs of the quaternion of y
  const Vec7 x = setup_pose(Vec3{0.1, 0.2, 0.3}, Vec3{0.0, 0.0, 0.0});
  const Vec6 delta = (Vec6() << 0.0, 0.0, 0.0, 2.0, 1.0, -1.5).finished();
  Vec7 y;
  ParamBlock::plus(ParamBlock::POSE, x.data(), delta.data(), y.data());

  Vec7 y_flip = y;
  y_flip.tail<4>() *= -1.0;
  Vec6 d, d_flip;
  ParamBlock::minus(ParamBlock::POSE, y.data(), x.data(), d.data());
  ParamBlock::minus(ParamBlock::POSE, y_flip.data(), x.data(), d_flip.data());
  ASSERT_TRUE(d.isApprox(delta, 1e-9));
  ASSERT_TRUE(d_flip.isApprox(delta, 1e-9));
}

TEST(ParamBlock, pose_minus_zero) {
  const Vec7 x = setup_pose(Vec3{0.3, -0.2, 0.7}, Vec3{1.0, 2.0, 3.0});
  Vec6 d;
  ParamBlock::minus(ParamBlock::POSE, x.data(), x.data(), d.data());
  ASSERT_LT(d.norm(), 1e-12);
}

TEST(ParamBlock, sizes) {
  struct Expected {
    ParamBlock::Type type;
    int param_size;
    int local_size;
  };
  const Expected expected[] = {{ParamBlock::POSE, 7, 6},
                               {ParamBlock::POSE_TILT, 7, 2},
                               {ParamBlock::EXTRINSIC, 7, 6},
                               {ParamBlock::FIDUCIAL, 7, 6},
                               {ParamBlock::POINT, 3, 3},
                               {ParamBlock::VELOCITY, 3, 3},
                               {ParamBlock::BIAS_ACC, 3, 3},
                               {ParamBlock::BIAS_GYR, 3, 3},
                               {ParamBlock::LEVER_ARM, 3, 3},
                               {ParamBlock::BASELINE, 3, 3},
                               {ParamBlock::TIME_DELAY, 1, 1},
                               {ParamBlock::SCALE, 1, 1},
                               {ParamBlock::INTRINSIC4, 4, 4},
                               {ParamBlock::INTRINSIC5, 5, 5},
                               {ParamBlock::INTRINSIC6, 6, 6},
                               {ParamBlock::INTRINSIC8, 8, 8},
                               {ParamBlock::INTRINSIC9, 9, 9},
                               {ParamBlock::INTRINSIC10, 10, 10}};
  for (const auto &e : expected) {
    ASSERT_EQ(ParamBlock::get_param_size(e.type), e.param_size);
    ASSERT_EQ(ParamBlock::get_local_size(e.type), e.local_size);
  }
}

TEST(ParamBlock, intrinsic_type) {
  for (const int size : {4, 5, 6, 8, 9, 10}) {
    const auto type = ParamBlock::intrinsic_type(size);
    ASSERT_EQ(ParamBlock::get_param_size(type), size);
    ASSERT_EQ(ParamBlock::get_local_size(type), size);
  }
}

TEST(ParamBlock, vector_types_plus_minus) {
  const ParamBlock::Type types[] = {ParamBlock::POINT,
                                    ParamBlock::VELOCITY,
                                    ParamBlock::BIAS_ACC,
                                    ParamBlock::BIAS_GYR,
                                    ParamBlock::LEVER_ARM,
                                    ParamBlock::BASELINE,
                                    ParamBlock::TIME_DELAY,
                                    ParamBlock::SCALE,
                                    ParamBlock::INTRINSIC4,
                                    ParamBlock::INTRINSIC5,
                                    ParamBlock::INTRINSIC6,
                                    ParamBlock::INTRINSIC8,
                                    ParamBlock::INTRINSIC9,
                                    ParamBlock::INTRINSIC10};
  for (const auto type : types) {
    const int size = ParamBlock::get_param_size(type);
    ASSERT_EQ(size, ParamBlock::get_local_size(type));

    const VecX x = VecX::LinSpaced(size, 1.0, 2.0);
    const VecX delta = VecX::LinSpaced(size, -0.5, 0.5);
    VecX y = VecX::Zero(size);
    ParamBlock::plus(type, x.data(), delta.data(), y.data());
    ASSERT_TRUE(y.isApprox(x + delta, 1e-12));

    VecX d = VecX::Zero(size);
    ParamBlock::minus(type, y.data(), x.data(), d.data());
    ASSERT_TRUE(d.isApprox(delta, 1e-12));
  }
}

TEST(ParamBlock, perturb_is_plus) {
  const Vec7 x = setup_pose(Vec3{0.3, -0.2, 0.7}, Vec3{1.0, 2.0, 3.0});
  for (int i = 0; i < 6; i++) {
    Vec7 y = x;
    ParamBlock::perturb(ParamBlock::POSE, i, 1e-3, y.data());

    Vec6 d;
    ParamBlock::minus(ParamBlock::POSE, y.data(), x.data(), d.data());
    Vec6 expected = Vec6::Zero();
    expected(i) = 1e-3;
    ASSERT_TRUE(d.isApprox(expected, 1e-9));
  }
}

TEST(PoseManifold, plus_minus) {
  PoseManifold m;
  const Vec7 x = setup_pose(Vec3{0.3, -0.2, 0.7}, Vec3{1.0, 2.0, 3.0});
  const Vec6 delta = (Vec6() << 0.1, -0.2, 0.3, 0.05, -0.1, 0.2).finished();

  Vec7 y;
  ASSERT_TRUE(m.Plus(x.data(), delta.data(), y.data()));
  Vec6 d;
  ASSERT_TRUE(m.Minus(y.data(), x.data(), d.data()));
  ASSERT_TRUE(d.isApprox(delta, 1e-9));
}

TEST(PoseManifold, minus_jacobian_is_left_inverse_of_plus_jacobian) {
  PoseManifold m;
  const Vec7 x = setup_pose(Vec3{0.3, -0.2, 0.7}, Vec3{1.0, 2.0, 3.0});

  Eigen::Matrix<double, 7, 6, Eigen::RowMajor> J_plus;
  Eigen::Matrix<double, 6, 7, Eigen::RowMajor> J_minus;
  ASSERT_TRUE(m.PlusJacobian(x.data(), J_plus.data()));
  ASSERT_TRUE(m.MinusJacobian(x.data(), J_minus.data()));
  ASSERT_TRUE((J_minus * J_plus).isApprox(Mat6::Identity(), 1e-12));
}

TEST(ParamBlock, pose_tilt_sizes) {
  ASSERT_EQ(ParamBlock::get_param_size(ParamBlock::POSE_TILT), 7);
  ASSERT_EQ(ParamBlock::get_local_size(ParamBlock::POSE_TILT), 2);
}

TEST(ParamBlock, plus_pose_tilt_in_place) {
  const Vec7 x = setup_pose(Vec3{0.3, -0.2, 0.7}, Vec3{1.0, 2.0, 3.0});
  const double delta[2] = {0.1, -0.05};

  Vec7 y;
  ParamBlock::plus(ParamBlock::POSE_TILT, x.data(), delta, y.data());
  ASSERT_TRUE(y.head<3>().isApprox(x.head<3>(), 1e-12));
  ASSERT_NEAR(y.tail<4>().norm(), 1.0, 1e-12);

  Vec7 z = x;
  ParamBlock::plus(ParamBlock::POSE_TILT, z.data(), delta, z.data());
  ASSERT_TRUE(z.isApprox(y, 1e-12));
}

TEST(ParamBlock, minus_pose_tilt_inverts_plus) {
  const Vec7 x = setup_pose(Vec3{0.3, -0.2, 0.7}, Vec3{1.0, 2.0, 3.0});
  const double delta[2] = {-0.15, 0.25};

  Vec7 y;
  ParamBlock::plus(ParamBlock::POSE_TILT, x.data(), delta, y.data());
  double d[2];
  ParamBlock::minus(ParamBlock::POSE_TILT, y.data(), x.data(), d);
  ASSERT_NEAR(d[0], delta[0], 1e-9);
  ASSERT_NEAR(d[1], delta[1], 1e-9);
}

TEST(ParamBlock, perturb_pose_tilt) {
  const Vec7 x = setup_pose(Vec3{0.3, -0.2, 0.7}, Vec3{1.0, 2.0, 3.0});
  for (int i = 0; i < 2; ++i) {
    Vec7 y = x;
    ParamBlock::perturb(ParamBlock::POSE_TILT, i, 1e-3, y.data());

    double d[2];
    ParamBlock::minus(ParamBlock::POSE_TILT, y.data(), x.data(), d);
    ASSERT_NEAR(d[i], 1e-3, 1e-9);
    ASSERT_NEAR(d[1 - i], 0.0, 1e-9);
  }
}

} // namespace cartesian
