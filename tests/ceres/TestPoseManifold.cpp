#include <gtest/gtest.h>

#include "ceres/PoseManifold.hpp"
#include "core/DataType.hpp"
#include "core/Transform.hpp"

namespace cartesian {

static Vec7 setup_pose() {
  return tf_vec(tf(euler321(Vec3{0.3, -0.2, 0.7}), Vec3{1.0, 2.0, 3.0}));
}

TEST(PoseManifold, sizes) {
  PoseManifold m;
  ASSERT_EQ(m.AmbientSize(), 7);
  ASSERT_EQ(m.TangentSize(), 6);
}

TEST(PoseManifold, plus_zero) {
  PoseManifold m;
  const Vec7 x = setup_pose();
  const Vec6 delta = Vec6::Zero();
  Vec7 x_plus;
  ASSERT_TRUE(m.Plus(x.data(), delta.data(), x_plus.data()));
  ASSERT_NEAR((x - x_plus).norm(), 0.0, 1e-12);
}

TEST(PoseManifold, plus_translation_and_unit_quaternion) {
  PoseManifold m;
  const Vec7 x = setup_pose();
  Vec6 delta;
  delta << 0.1, -0.2, 0.3, 0.02, -0.01, 0.03;
  Vec7 x_plus;
  ASSERT_TRUE(m.Plus(x.data(), delta.data(), x_plus.data()));

  const Vec3 r_expected = x.head<3>() + delta.head<3>();
  ASSERT_NEAR((x_plus.head<3>() - r_expected).norm(), 0.0, 1e-12);

  ASSERT_NEAR(x_plus.tail<4>().norm(), 1.0, 1e-12);
  ASSERT_GT((x_plus.tail<4>() - x.tail<4>()).norm(), 1e-4);
}

TEST(PoseManifold, plus_jacobian) {
  PoseManifold m;
  const Vec7 x = setup_pose();
  Eigen::Matrix<double, 7, 6, Eigen::RowMajor> J;
  ASSERT_TRUE(m.PlusJacobian(x.data(), J.data()));

  Eigen::Matrix<double, 6, 6> top = J.topRows<6>();
  ASSERT_NEAR((top - Mat6::Identity()).norm(), 0.0, 1e-12);
  ASSERT_NEAR(J.bottomRows<1>().norm(), 0.0, 1e-12);
}

TEST(PoseManifold, minus_zero) {
  PoseManifold m;
  const Vec7 x = setup_pose();
  Vec6 d;
  ASSERT_TRUE(m.Minus(x.data(), x.data(), d.data()));
  ASSERT_NEAR(d.norm(), 0.0, 1e-12);
}

TEST(PoseManifold, plus_minus_roundtrip) {
  PoseManifold m;
  const Vec7 x = setup_pose();
  Vec6 delta;
  delta << 0.1, -0.2, 0.3, 0.02, -0.01, 0.03;

  Vec7 y;
  ASSERT_TRUE(m.Plus(x.data(), delta.data(), y.data()));

  // minus(plus(x, d), x) = d
  Vec6 delta_est;
  ASSERT_TRUE(m.Minus(y.data(), x.data(), delta_est.data()));
  ASSERT_NEAR((delta - delta_est).norm(), 0.0, 1e-9);

  // plus(x, minus(y, x)) = y
  Vec7 y_est;
  ASSERT_TRUE(m.Plus(x.data(), delta_est.data(), y_est.data()));
  ASSERT_NEAR((tf(y.data()) - tf(y_est.data())).norm(), 0.0, 1e-9);
}

TEST(PoseManifold, minus_jacobian) {
  PoseManifold m;
  const Vec7 x = setup_pose();
  Eigen::Matrix<double, 6, 7, Eigen::RowMajor> J;
  ASSERT_TRUE(m.MinusJacobian(x.data(), J.data()));

  ASSERT_NEAR((J.leftCols<6>() - Mat6::Identity()).norm(), 0.0, 1e-12);
  ASSERT_NEAR(J.rightCols<1>().norm(), 0.0, 1e-12);
}

TEST(PoseManifold, plus_keeps_unit_quaternion_for_large_delta) {
  PoseManifold m;
  const Vec7 x = setup_pose();
  Vec6 delta;
  delta << 0.0, 0.0, 0.0, 1.5, -2.0, 1.0;
  Vec7 x_plus;
  ASSERT_TRUE(m.Plus(x.data(), delta.data(), x_plus.data()));
  ASSERT_NEAR(x_plus.tail<4>().norm(), 1.0, 1e-12);
}

TEST(PoseManifold, plus_works_in_place) {
  PoseManifold m;
  const Vec7 x = setup_pose();
  Vec6 delta;
  delta << 0.1, -0.2, 0.3, 0.02, -0.01, 0.03;

  Vec7 expected;
  ASSERT_TRUE(m.Plus(x.data(), delta.data(), expected.data()));

  Vec7 inplace = x;
  ASSERT_TRUE(m.Plus(inplace.data(), delta.data(), inplace.data()));
  ASSERT_NEAR((inplace - expected).norm(), 0.0, 1e-12);
}

} // namespace cartesian
