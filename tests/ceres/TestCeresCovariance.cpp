#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "ceres/CeresBlock.hpp"
#include "ceres/CeresCovariance.hpp"
#include "ceres/PoseManifold.hpp"
#include "core/Transform.hpp"
#include "factors/BetweenFactor.hpp"

namespace cartesian {

/** The residual of a measurement `z` of `a * x + b * y`, of noise 1 */
struct LinearResidual {
  double a;
  double b;
  double z;

  template <typename T>
  bool operator()(const T *const x, const T *const y, T *r) const {
    r[0] = T(a) * x[0] + T(b) * y[0] - T(z);
    return true;
  }
};

/** Add a measurement of `a * x + b * y` to `problem` */
static void add_linear(ceres::Problem &problem,
                       const double a,
                       const double b,
                       double &x,
                       double &y) {
  using Cost = ceres::AutoDiffCostFunction<LinearResidual, 1, 1, 1>;
  auto cost = new Cost(new LinearResidual{a, b, 0.0});
  problem.AddResidualBlock(cost, nullptr, &x, &y);
}

TEST(CeresCovariance, linear) {
  // J = [1 0; 1 2], inv(J^T J) = [1 -0.5; -0.5 0.5]
  double x = 0.0;
  double y = 0.0;
  ceres::Problem problem;
  add_linear(problem, 1.0, 0.0, x, y);
  add_linear(problem, 1.0, 2.0, x, y);

  CeresCovariance estimator;
  ASSERT_OK(estimator.estimate(problem, {{"x", &x}, {"y", &y}}));
  ASSERT_NEAR(estimator.get_covariance("x")(0, 0), 1.0, 1e-9);
  ASSERT_NEAR(estimator.get_covariance("y")(0, 0), 0.5, 1e-9);
  ASSERT_NEAR(estimator.get_covariance("x", "y")(0, 0), -0.5, 1e-9);
  ASSERT_NEAR(estimator.get_sigma("y")(0), std::sqrt(0.5), 1e-9);

  // The joint covariance is in the order of the names given
  Mat2 expected;
  expected << 0.5, -0.5, -0.5, 1.0;
  const MatX joint = estimator.get_joint_covariance({"y", "x"});
  ASSERT_NEAR((joint - expected).norm(), 0.0, 1e-9);

  // Scaled by the variance
  ASSERT_OK(estimator.estimate(problem, {{"x", &x}, {"y", &y}}, 4.0));
  ASSERT_NEAR(estimator.covar(0, 1), -2.0, 1e-9);

  // y is marginalized out if it is free, and known if it is constant
  ASSERT_OK(estimator.estimate(problem, {{"x", &x}}));
  ASSERT_NEAR(estimator.get_covariance("x")(0, 0), 1.0, 1e-9);
  problem.SetParameterBlockConstant(&y);
  ASSERT_OK(estimator.estimate(problem, {{"x", &x}}));
  ASSERT_NEAR(estimator.get_covariance("x")(0, 0), 0.5, 1e-9);
}

TEST(CeresCovariance, poses) {
  // Odometry from a fixed pose i to j and to k, without errors
  const Mat4 T_i = tf(euler321(Vec3{0.3, -0.2, 0.7}), Vec3{1.0, 2.0, 3.0});
  const Mat4 T_ij = tf(euler321(Vec3{0.1, 0.2, -0.3}), Vec3{0.5, 0.1, -0.2});
  const Mat4 T_jk = tf(euler321(Vec3{-0.2, 0.1, 0.4}), Vec3{0.3, -0.4, 0.1});
  const Mat4 T_j = T_i * T_ij;
  const Mat4 T_k = T_j * T_jk;
  Vec7 pose_i = tf_vec(T_i);
  Vec7 pose_j = tf_vec(T_j);
  Vec7 pose_k = tf_vec(T_k);

  Vec6 var;
  var << 1e-2, 2e-2, 3e-2, 1e-4, 2e-4, 3e-4;
  const Mat6 covar = var.asDiagonal();
  double *i = pose_i.data();
  double *j = pose_j.data();
  double *k = pose_k.data();

  // The manifold and the blocks have to outlive the problem
  PoseManifold manifold;
  std::vector<CeresBlock> blocks;
  ceres::Problem::Options options;
  options.manifold_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  options.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  ceres::Problem problem(options);
  for (double *pose : {i, j, k}) {
    problem.AddParameterBlock(pose, 7, &manifold);
  }
  problem.SetParameterBlockConstant(i);
  const auto factor_ij = BetweenFactor::create(i, j, T_ij, covar);
  const auto factor_jk = BetweenFactor::create(j, k, T_jk, covar);
  blocks.push_back(add_factor(problem, factor_ij));
  blocks.push_back(add_factor(problem, factor_jk));

  CeresCovariance estimator;
  ASSERT_OK(estimator.estimate(problem, {{"j", j}, {"k", k}}));
  ASSERT_EQ(estimator.covar.rows(), 12);
  ASSERT_EQ(estimator.get_sigma("j").size(), 6);

  // The position of j has the noise of the odometry, rotated to the world
  const Mat3 C_i = tf_rot(T_i);
  const Mat3 expected = C_i * covar.topLeftCorner<3, 3>() * C_i.transpose();
  const MatX covar_j = estimator.get_covariance("j");
  const MatX covar_r = covar_j.topLeftCorner(3, 3);
  ASSERT_NEAR((covar_r - expected).norm(), 0.0, 1e-9);

  // The position of k moves with the one of j, and is less certain
  const MatX covar_jk = estimator.get_covariance("j", "k");
  const MatX covar_kj = estimator.get_covariance("k", "j");
  const MatX cross_r = covar_jk.topLeftCorner(3, 3);
  ASSERT_NEAR((cross_r - expected).norm(), 0.0, 1e-9);
  ASSERT_NEAR((covar_jk - covar_kj.transpose()).norm(), 0.0, 1e-12);
  const MatX covar_k = estimator.get_covariance("k");
  ASSERT_GT(covar_k.trace(), covar_j.trace());
}

TEST(CeresCovariance, errors) {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  ceres::Problem problem;
  add_linear(problem, 1.0, 0.0, x, y);
  add_linear(problem, 1.0, 2.0, x, y);

  CeresCovariance estimator;
  ASSERT_OK(estimator.estimate(problem, {}));
  ASSERT_OK(estimator.estimate(problem, {{"x", &x}}));

  // A parameter not in the problem, after it the estimate before is gone
  const auto missing = estimator.estimate(problem, {{"z", &z}});
  ASSERT_EQ(missing.code, Status::INVALID_ARGUMENT);
  ASSERT_TRUE(estimator.blocks.empty());
  ASSERT_EQ(estimator.covar.size(), 0);

  // The same parameter with two names
  const auto twice = estimator.estimate(problem, {{"a", &x}, {"b", &x}});
  ASSERT_EQ(twice.code, Status::INVALID_ARGUMENT);

  // A fixed parameter
  problem.SetParameterBlockConstant(&y);
  const auto fixed = estimator.estimate(problem, {{"y", &y}});
  ASSERT_EQ(fixed.code, Status::INVALID_ARGUMENT);

  // Only x + y is measured, not x and y
  ceres::Problem free_problem;
  add_linear(free_problem, 1.0, 1.0, x, y);
  const auto free = estimator.estimate(free_problem, {{"x", &x}});
  ASSERT_EQ(free.code, Status::FAILED_PRECONDITION);
}

} // namespace cartesian
