#include <gtest/gtest.h>

#include "ceres/TiltManifold.hpp"
#include "core/DataType.hpp"
#include "core/Transform.hpp"

namespace cartesian {

static Vec7 setup_pose() {
  const Mat3 C = euler321(Vec3{0.3, -0.2, 0.7});
  const Vec3 r{1.0, 2.0, 3.0};
  return tf_vec(tf(C, r));
}

TEST(TiltManifold, sizes) {
  TiltManifold m;
  ASSERT_EQ(m.AmbientSize(), 7);
  ASSERT_EQ(m.TangentSize(), 2);
}

TEST(TiltManifold, plus_zero) {
  TiltManifold m;
  const Vec7 x = setup_pose();
  const double delta[2] = {0.0, 0.0};
  Vec7 x_plus;
  ASSERT_TRUE(m.Plus(x.data(), delta, x_plus.data()));
  ASSERT_NEAR((x - x_plus).norm(), 0.0, 1e-12);
}

TEST(TiltManifold, plus_fixes_translation_and_yaw) {
  TiltManifold m;
  const Vec7 x = setup_pose();
  const double delta[2] = {0.05, -0.03};
  Vec7 x_plus;
  ASSERT_TRUE(m.Plus(x.data(), delta, x_plus.data()));

  // Translation unchanged
  ASSERT_NEAR((tf_trans(tf(x)) - tf_trans(tf(x_plus))).norm(), 0.0, 1e-12);

  // Unit quaternion
  ASSERT_NEAR(x_plus.tail<4>().norm(), 1.0, 1e-12);

  // Rotation changed
  const Mat3 C = tf_rot(tf(x));
  const Mat3 C_plus = tf_rot(tf(x_plus));
  ASSERT_GT((C - C_plus).norm(), 1e-3);

  // The applied rotation dC = C_plus * C^T is a pure world x-y rotation, so it
  // has no component about the world z axis (gravity), i.e. yaw is unchanged.
  const Mat3 dC = C_plus * C.transpose();
  const Eigen::AngleAxisd aa{dC};
  ASSERT_NEAR((aa.angle() * aa.axis()).z(), 0.0, 1e-12);
}

TEST(TiltManifold, plus_jacobian) {
  TiltManifold m;
  const Vec7 x = setup_pose();

  // Analytical
  Eigen::Matrix<double, 7, 2, Eigen::RowMajor> J;
  ASSERT_TRUE(m.PlusJacobian(x.data(), J.data()));

  // Numerical: express the tilt update as a local rotation C^T * C_plus
  const double h = 1e-6;
  const Mat3 C = tf_rot(tf(x));
  for (int i = 0; i < 2; ++i) {
    double delta[2] = {0.0, 0.0};
    delta[i] = h;
    Vec7 x_plus;
    ASSERT_TRUE(m.Plus(x.data(), delta, x_plus.data()));

    const Mat3 dC = C.transpose() * tf_rot(tf(x_plus));
    const Eigen::AngleAxisd aa{dC};
    const Vec3 dalpha = aa.angle() * aa.axis() / h;

    ASSERT_NEAR((J.block<3, 1>(0, i)).norm(), 0.0, 1e-12); // translation
    ASSERT_NEAR((J.block<3, 1>(3, i) - dalpha).norm(), 0.0, 1e-5);
    ASSERT_NEAR(J(6, i), 0.0, 1e-12); // qw
  }
}

TEST(TiltManifold, minus_zero) {
  TiltManifold m;
  const Vec7 x = setup_pose();
  double d[2];
  ASSERT_TRUE(m.Minus(x.data(), x.data(), d));
  ASSERT_NEAR(d[0], 0.0, 1e-12);
  ASSERT_NEAR(d[1], 0.0, 1e-12);
}

TEST(TiltManifold, plus_minus_roundtrip) {
  TiltManifold m;
  const Vec7 x = setup_pose();
  const double delta[2] = {0.2, -0.3};
  Vec7 y;
  ASSERT_TRUE(m.Plus(x.data(), delta, y.data()));

  double d[2];
  ASSERT_TRUE(m.Minus(y.data(), x.data(), d));
  ASSERT_NEAR(d[0], delta[0], 1e-9);
  ASSERT_NEAR(d[1], delta[1], 1e-9);
}

TEST(TiltManifold, minus_ignores_translation) {
  TiltManifold m;
  const Vec7 x = setup_pose();
  Vec7 y = x;
  y.head<3>() += Vec3{1.0, -2.0, 0.5};
  double d[2];
  ASSERT_TRUE(m.Minus(y.data(), x.data(), d));
  ASSERT_NEAR(d[0], 0.0, 1e-12);
  ASSERT_NEAR(d[1], 0.0, 1e-12);
}

TEST(TiltManifold, minus_jacobian_is_not_implemented) {
  TiltManifold m;
  const Vec7 x = setup_pose();
  Eigen::Matrix<double, 2, 7, Eigen::RowMajor> J;
  ASSERT_FALSE(m.MinusJacobian(x.data(), J.data()));
}

TEST(TiltManifold, plus_keeps_translation_for_large_delta) {
  TiltManifold m;
  const Vec7 x = setup_pose();
  const double delta[2] = {0.5, -0.4};
  Vec7 x_plus;
  ASSERT_TRUE(m.Plus(x.data(), delta, x_plus.data()));
  ASSERT_NEAR((x.head<3>() - x_plus.head<3>()).norm(), 0.0, 1e-12);
  ASSERT_NEAR(x_plus.tail<4>().norm(), 1.0, 1e-12);
}

TEST(TiltManifold, plus_jacobian_translation_and_qw_rows_are_zero) {
  TiltManifold m;
  const Vec7 x = setup_pose();
  Eigen::Matrix<double, 7, 2, Eigen::RowMajor> J;
  J.setConstant(1.0);
  ASSERT_TRUE(m.PlusJacobian(x.data(), J.data()));
  ASSERT_NEAR(J.topRows<3>().norm(), 0.0, 1e-12);
  ASSERT_NEAR(J.bottomRows<1>().norm(), 0.0, 1e-12);
}

TEST(TiltManifold, plus_jacobian_of_identity_rotation) {
  TiltManifold m;
  const Vec7 x = tf_vec(tf(Mat3::Identity(), Vec3{1.0, 2.0, 3.0}));
  Eigen::Matrix<double, 7, 2, Eigen::RowMajor> J;
  ASSERT_TRUE(m.PlusJacobian(x.data(), J.data()));

  // Local frame equals world frame, so the rotation rows are [I2; 0]
  Eigen::Matrix<double, 3, 2> expected;
  expected << 1.0, 0.0, 0.0, 1.0, 0.0, 0.0;
  ASSERT_NEAR((J.block<3, 2>(3, 0) - expected).norm(), 0.0, 1e-12);
}

/** Residual that is zero when the body z axis is the world z axis */
struct TiltCost {
  static ceres::CostFunction *create() {
    return new ceres::AutoDiffCostFunction<TiltCost, 3, 7>(new TiltCost());
  }

  template <typename T>
  bool operator()(const T *x, T *r) const {
    Eigen::Quaternion<T> q{x[6], x[3], x[4], x[5]};
    const Eigen::Matrix<T, 3, 3> C = q.toRotationMatrix();
    r[0] = C(2, 0);
    r[1] = C(2, 1);
    r[2] = C(2, 2) - T(1.0);
    return true;
  }
};

TEST(TiltManifold, solve_with_tilt_manifold_keeps_translation_and_aligns_tilt) {
  Vec7 x = setup_pose();
  const Vec7 x0 = x;

  // Align the body z axis with the world z axis, only the tilt may change
  ceres::Problem problem;
  problem.AddResidualBlock(TiltCost::create(), nullptr, x.data());
  problem.SetManifold(x.data(), new TiltManifold());

  ceres::Solver::Options options;
  options.linear_solver_type = ceres::DENSE_QR;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  ASSERT_TRUE(summary.IsSolutionUsable());

  // Translation unchanged, body z axis aligned with the world z axis
  ASSERT_NEAR((x.head<3>() - x0.head<3>()).norm(), 0.0, 1e-12);
  const Mat3 C = tf_rot(tf(x));
  ASSERT_NEAR((C.row(2) - Vec3{0.0, 0.0, 1.0}.transpose()).norm(), 0.0, 1e-6);
}

} // namespace cartesian
