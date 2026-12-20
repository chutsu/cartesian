#include <gtest/gtest.h>

#include "AffineFactor.hpp"
#include "ceres/CeresBlock.hpp"
#include "core/Core.hpp"

namespace cartesian {

TEST(CeresBlock, add_factor) {
  Vec3 v{1.0, 2.0, 3.0};
  const auto factor = std::make_shared<AffineFactor>(v.data(),
                                                     setup_A(),
                                                     Vec2{0.0, 0.0});
  ceres::Problem::Options options;
  options.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  ceres::Problem problem{options};
  const auto block = add_factor(problem, factor);

  ASSERT_TRUE(block.id != nullptr);
  ASSERT_TRUE(block.cost != nullptr);
  ASSERT_EQ(problem.NumResidualBlocks(), 1);
  ASSERT_EQ(problem.NumParameterBlocks(), 1);
}

TEST(CeresBlock, add_factor_with_loss) {
  Vec3 v{1.0, 2.0, 3.0};
  const auto factor = std::make_shared<AffineFactor>(v.data(),
                                                     setup_A(),
                                                     Vec2{0.0, 0.0});
  ceres::Problem::Options options;
  options.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  ceres::Problem problem{options};
  const auto block = add_factor(problem, factor, new ceres::HuberLoss(1.0));

  ASSERT_TRUE(block.id != nullptr);
  ASSERT_EQ(problem.GetLossFunctionForResidualBlock(block.id) != nullptr, true);
  ASSERT_EQ(problem.GetCostFunctionForResidualBlock(block.id), block.cost.get());
}

TEST(CeresBlock, add_factor_without_loss) {
  Vec3 v{1.0, 2.0, 3.0};
  const auto factor = std::make_shared<AffineFactor>(v.data(),
                                                     setup_A(),
                                                     Vec2{0.0, 0.0});
  ceres::Problem::Options options;
  options.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  ceres::Problem problem{options};
  const auto block = add_factor(problem, factor);
  ASSERT_TRUE(problem.GetLossFunctionForResidualBlock(block.id) == nullptr);
}

TEST(CeresBlock, add_factors_share_parameter_block) {
  Vec3 v{1.0, 2.0, 3.0};
  const auto f0 = std::make_shared<AffineFactor>(v.data(), setup_A(), Vec2::Zero());
  const auto f1 = std::make_shared<AffineFactor>(v.data(), setup_A(), Vec2::Ones());
  ceres::Problem::Options options;
  options.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  ceres::Problem problem{options};
  const auto b0 = add_factor(problem, f0);
  const auto b1 = add_factor(problem, f1);
  ASSERT_EQ(problem.NumResidualBlocks(), 2);
  ASSERT_EQ(problem.NumParameterBlocks(), 1);
  ASSERT_TRUE(b0.id != b1.id);
}

TEST(CeresBlock, huber_loss_reduces_outlier_influence) {
  const Vec3 v_gt{1.0, 2.0, 3.0};
  const auto A = setup_A();
  Eigen::Matrix<double, 2, 3> A1;
  A1 << 1.0, 0.0, 0.0, 0.0, 1.0, 0.0;
  Eigen::Matrix<double, 2, 3> A2;
  A2 << 0.0, 0.0, 1.0, 1.0, 1.0, 1.0;

  auto solve = [&](ceres::LossFunction *(*make_loss)()) {
    Vec3 v{0.0, 0.0, 0.0};
    const auto f0 = std::make_shared<AffineFactor>(v.data(), A, A * v_gt);
    const auto f1 = std::make_shared<AffineFactor>(v.data(), A1, A1 * v_gt);
    const auto f2 = std::make_shared<AffineFactor>(v.data(), A2, A2 * v_gt);
    // Outlier measurement
    const auto f3 = std::make_shared<AffineFactor>(v.data(),
                                                   A1,
                                                   A1 * v_gt + Vec2{50.0, -50.0});

    ceres::Problem::Options options;
    options.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    options.loss_function_ownership = ceres::TAKE_OWNERSHIP;
    ceres::Problem problem{options};
    const auto b0 = add_factor(problem, f0, make_loss());
    const auto b1 = add_factor(problem, f1, make_loss());
    const auto b2 = add_factor(problem, f2, make_loss());
    const auto b3 = add_factor(problem, f3, make_loss());

    ceres::Solver::Options solver_options;
    solver_options.linear_solver_type = ceres::DENSE_QR;
    ceres::Solver::Summary summary;
    ceres::Solve(solver_options, &problem, &summary);
    return (v - v_gt).norm();
  };

  const double err_l2 = solve([]() -> ceres::LossFunction * { return nullptr; });
  const double err_huber =
      solve([]() -> ceres::LossFunction * { return new ceres::HuberLoss(1.0); });
  ASSERT_GT(err_l2, 1.0);
  ASSERT_LT(err_huber, err_l2);
}

} // namespace cartesian
