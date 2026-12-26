#include <gtest/gtest.h>

#include "calib/CalibTargetGeometry.hpp"
#include "core/Transform.hpp"
#include "factors/LidarPlaneFactor.hpp"
#include "lidar/LidarGeometry.hpp"

namespace cartesian {

/** Poses of a LiDAR, a target and a view, and a point of the target */
struct LidarPlaneSetup {
  Mat4 T_C0T0 = tf(euler321(Vec3{0.2, -0.1, 0.3}), Vec3{0.1, -0.2, 1.5});
  Mat4 T_T0Tj = tf(euler321(Vec3{-0.1, 0.2, 0.1}), Vec3{0.5, 0.1, 0.0});
  Mat4 T_C0L = tf(euler321(Vec3{0.05, 0.3, -0.2}), Vec3{0.1, 0.05, -0.1});
  Vec7 relpose = tf_vec(T_C0T0);
  double scale = 1.02; ///< LiDAR ranges 2% short
  CalibTargetGeometry::Ptr target;
  LidarGeometry::Ptr lidar;

  LidarPlaneSetup() {
    const std::map<int, Vec3> points{{0, Vec3::Zero()}};
    target = std::make_shared<CalibTargetGeometry>(1, tf_vec(T_T0Tj), points);
    lidar = std::make_shared<LidarGeometry>(0, tf_vec(T_C0L));
    lidar->scale = scale;
  }

  /** The LiDAR point of `p_Tj`, its range short by the scale */
  Vec3 lidar_point(const Vec3 &p_Tj) const {
    const Mat4 T_LTj = tf_inv(T_C0L) * T_C0T0 * T_T0Tj;
    return tf_point(T_LTj, p_Tj) / scale;
  }
};

TEST(LidarPlaneFactor, residual) {
  LidarPlaneSetup setup;
  double *T = setup.relpose.data();
  const auto &target = setup.target;
  const auto &lidar = setup.lidar;
  const double sigma = 0.02;

  // A point on the plane of the target
  const Vec3 on = setup.lidar_point(Vec3{0.3, 0.2, 0.0});
  auto factor = LidarPlaneFactor::create(T, target, lidar, on, sigma);
  double r = 0.0;
  ASSERT_TRUE(factor->eval(factor->param_ptrs.data(), &r));
  ASSERT_NEAR(r, 0.0, 1e-9);

  // 5 cm in front of the plane
  const Vec3 off = setup.lidar_point(Vec3{0.3, 0.2, 0.05});
  factor = LidarPlaneFactor::create(T, target, lidar, off, sigma);
  ASSERT_TRUE(factor->eval(factor->param_ptrs.data(), &r));
  ASSERT_NEAR(factor->distance, 0.05, 1e-9);
  ASSERT_NEAR(r, 0.05 / (setup.scale * sigma), 1e-9);
}

TEST(LidarPlaneFactor, edge) {
  LidarPlaneSetup setup;
  double *T = setup.relpose.data();
  const auto &target = setup.target;
  const auto &lidar = setup.lidar;

  // A point 2 cm outside the edge x = 1 of the board
  const Vec3 n{1.0, 0.0, 0.0};
  const Vec3 p_L = setup.lidar_point(Vec3{1.02, 0.3, 0.0});
  auto f = LidarPlaneFactor::create(T, target, lidar, p_L, 0.01, n, 1.0);
  double r = 0.0;
  ASSERT_TRUE(f->eval(f->param_ptrs.data(), &r));
  ASSERT_NEAR(f->distance, 0.02, 1e-9);
  ASSERT_NEAR(r, 0.02 / (setup.scale * 0.01), 1e-9);

  const double h = 1e-8;
  const double tol = 1e-4;
  ASSERT_TRUE(f->check_jacobian(0, "J_relpose", h, tol));
  ASSERT_TRUE(f->check_jacobian(1, "J_target_extrinsic", h, tol));
  ASSERT_TRUE(f->check_jacobian(2, "J_lidar_extrinsic", h, tol));
  ASSERT_TRUE(f->check_jacobian(3, "J_lidar_scale", h, tol));
}

TEST(LidarPlaneFactor, jacobians) {
  LidarPlaneSetup setup;
  double *T = setup.relpose.data();
  const auto &target = setup.target;
  const auto &lidar = setup.lidar;
  const Vec3 p_L = setup.lidar_point(Vec3{0.4, -0.1, 0.03});
  auto factor = LidarPlaneFactor::create(T, target, lidar, p_L, 0.01);

  const double h = 1e-8;
  const double tol = 1e-4;
  ASSERT_TRUE(factor->check_jacobian(0, "J_relpose", h, tol));
  ASSERT_TRUE(factor->check_jacobian(1, "J_target_extrinsic", h, tol));
  ASSERT_TRUE(factor->check_jacobian(2, "J_lidar_extrinsic", h, tol));
  ASSERT_TRUE(factor->check_jacobian(3, "J_lidar_scale", h, tol));
}

} // namespace cartesian
