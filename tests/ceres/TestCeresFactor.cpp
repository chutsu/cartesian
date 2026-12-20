#include <gtest/gtest.h>

#include "AffineFactor.hpp"
#include "ceres/CeresBlock.hpp"
#include "ceres/CeresFactor.hpp"
#include "ceres/PoseManifold.hpp"
#include "core/Core.hpp"
#include "factors/BetweenFactor.hpp"

namespace cartesian {

static Vec7 pose_i() {
  return tf_vec(tf(euler321(Vec3{0.3, -0.2, 0.7}), Vec3{1.0, 2.0, 3.0}));
}

static Vec7 pose_j() {
  return tf_vec(tf(euler321(Vec3{0.5, 0.1, 1.0}), Vec3{1.5, 2.2, 2.7}));
}

TEST(CeresFactor, sizes) {
  Vec3 v{1.0, 2.0, 3.0};
  const auto factor =
      std::make_shared<AffineFactor>(v.data(), setup_A(), Vec2{0.0, 0.0});
  const auto cost = CeresFactor::create(factor);
  ASSERT_EQ(cost->num_residuals(), 2);
  ASSERT_EQ(cost->parameter_block_sizes().size(), 1u);
  ASSERT_EQ(cost->parameter_block_sizes()[0], 3);
  ASSERT_EQ(cost->factor(), factor);
  ASSERT_EQ(cost->get_param_ptrs(), factor->get_param_ptrs());
}

TEST(CeresFactor, sizes_of_pose_factor) {
  Vec7 i = pose_i();
  Vec7 j = pose_j();
  const auto factor = BetweenFactor::create(i.data(),
                                            j.data(),
                                            Mat4::Identity(),
                                            Mat6::Identity());
  const auto cost = CeresFactor::create(factor);
  ASSERT_EQ(cost->num_residuals(), 6);
  ASSERT_EQ(cost->parameter_block_sizes().size(), 2u);
  ASSERT_EQ(cost->parameter_block_sizes()[0], 7);
  ASSERT_EQ(cost->parameter_block_sizes()[1], 7);
}

TEST(CeresFactor, evaluate_without_jacobians) {
  Vec3 v{1.0, 2.0, 3.0};
  const Vec2 b{1.0, -1.0};
  const auto factor = std::make_shared<AffineFactor>(v.data(), setup_A(), b);
  const auto cost = CeresFactor::create(factor);

  const double *params[1] = {v.data()};
  Vec2 res;
  ASSERT_TRUE(cost->Evaluate(params, res.data(), nullptr));
  ASSERT_NEAR((res - (setup_A() * v - b)).norm(), 0.0, 1e-12);
}

TEST(CeresFactor, jacobian_of_vector_param_is_not_padded) {
  Vec3 v{1.0, 2.0, 3.0};
  const auto factor =
      std::make_shared<AffineFactor>(v.data(), setup_A(), Vec2{1.0, -1.0});
  const auto cost = CeresFactor::create(factor);

  const double *params[1] = {v.data()};
  Vec2 res;
  Eigen::Matrix<double, 2, 3, Eigen::RowMajor> J;
  double *jacs[1] = {J.data()};
  ASSERT_TRUE(cost->Evaluate(params, res.data(), jacs));
  ASSERT_NEAR((J - setup_A()).norm(), 0.0, 1e-12);
}

TEST(CeresFactor, jacobian_of_pose_is_padded_with_a_zero_column) {
  Vec7 i = pose_i();
  Vec7 j = pose_j();
  const Mat4 T_err = tf(euler321(Vec3{0.0, 0.0, 0.05}), Vec3{0.1, 0.0, 0.0});
  const Mat4 T_ij = tf(i.data()).inverse() * tf(j.data()) * T_err;
  const auto factor =
      BetweenFactor::create(i.data(), j.data(), T_ij, Mat6::Identity());
  const auto cost = CeresFactor::create(factor);

  // Minimal jacobians of the factor
  const auto ptrs = factor->get_param_ptrs();
  Vec6 res_min;
  Eigen::Matrix<double, 6, 6, Eigen::RowMajor> Ji_min;
  Eigen::Matrix<double, 6, 6, Eigen::RowMajor> Jj_min;
  double *min_jacs[2] = {Ji_min.data(), Jj_min.data()};
  ASSERT_TRUE(factor->eval(ptrs.data(), res_min.data(), min_jacs));

  // Jacobians of the cost function
  const double *params[2] = {i.data(), j.data()};
  Vec6 res;
  Eigen::Matrix<double, 6, 7, Eigen::RowMajor> Ji;
  Eigen::Matrix<double, 6, 7, Eigen::RowMajor> Jj;
  double *jacs[2] = {Ji.data(), Jj.data()};
  ASSERT_TRUE(cost->Evaluate(params, res.data(), jacs));

  ASSERT_NEAR((res - res_min).norm(), 0.0, 1e-12);
  ASSERT_NEAR((Ji.leftCols<6>() - Ji_min).norm(), 0.0, 1e-12);
  ASSERT_NEAR((Jj.leftCols<6>() - Jj_min).norm(), 0.0, 1e-12);
  ASSERT_NEAR(Ji.rightCols<1>().norm(), 0.0, 1e-12);
  ASSERT_NEAR(Jj.rightCols<1>().norm(), 0.0, 1e-12);
}

TEST(CeresFactor, skips_jacobians_ceres_does_not_ask_for) {
  Vec7 i = pose_i();
  Vec7 j = pose_j();
  const auto factor = BetweenFactor::create(i.data(),
                                            j.data(),
                                            Mat4::Identity(),
                                            Mat6::Identity());
  const auto cost = CeresFactor::create(factor);

  const double *params[2] = {i.data(), j.data()};
  Vec6 res;
  Eigen::Matrix<double, 6, 7, Eigen::RowMajor> Jj;
  Jj.setConstant(-1.0);
  double *jacs[2] = {nullptr, Jj.data()};
  ASSERT_TRUE(cost->Evaluate(params, res.data(), jacs));
  ASSERT_GT(Jj.leftCols<6>().norm(), 1e-6);
  ASSERT_NEAR(Jj.rightCols<1>().norm(), 0.0, 1e-12);
}

TEST(CeresFactor, solve_linear_problem) {
  Vec3 v{5.0, -3.0, 2.0};
  const Vec3 v_gt{1.0, 2.0, 3.0};
  const auto A = setup_A();

  // Three factors that together fully constrain v
  const auto f0 = std::make_shared<AffineFactor>(v.data(), A, A * v_gt);
  const auto f1 =
      std::make_shared<AffineFactor>(v.data(),
                                     (Eigen::Matrix<double, 2, 3>() << 0.0,
                                      0.0,
                                      1.0,
                                      0.0,
                                      1.0,
                                      0.0)
                                         .finished(),
                                     Vec2{v_gt(2), v_gt(1)});

  ceres::Problem::Options options;
  options.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  ceres::Problem problem{options};
  // The cost functions have to outlive the problem
  const auto b0 = add_factor(problem, f0);
  const auto b1 = add_factor(problem, f1);

  ceres::Solver::Options solver_options;
  solver_options.linear_solver_type = ceres::DENSE_QR;
  ceres::Solver::Summary summary;
  ceres::Solve(solver_options, &problem, &summary);

  ASSERT_TRUE(summary.IsSolutionUsable());
  ASSERT_TRUE(b0.id != nullptr && b1.id != nullptr);
  ASSERT_NEAR((v - v_gt).norm(), 0.0, 1e-6);
}

TEST(CeresFactor, solve_pose_problem_with_pose_manifold) {
  Vec7 i = pose_i();
  Vec7 j = pose_j();
  const Mat4 T_ij = tf(i.data()).inverse() * tf(j.data());

  // Perturb j, keep i fixed
  Vec7 j_est = j;
  Vec6 delta;
  delta << 0.2, -0.1, 0.15, 0.05, -0.04, 0.03;
  ParamBlock::plus(ParamBlock::POSE, j.data(), delta.data(), j_est.data());

  const auto factor =
      BetweenFactor::create(i.data(), j_est.data(), T_ij, Mat6::Identity());
  ceres::Problem::Options options;
  options.cost_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
  ceres::Problem problem{options};
  const auto block = add_factor(problem, factor); // Keeps the cost alive
  problem.SetManifold(i.data(), new PoseManifold());
  problem.SetManifold(j_est.data(), new PoseManifold());
  problem.SetParameterBlockConstant(i.data());

  ceres::Solver::Options solver_options;
  solver_options.linear_solver_type = ceres::DENSE_QR;
  ceres::Solver::Summary summary;
  ceres::Solve(solver_options, &problem, &summary);

  ASSERT_TRUE(summary.IsSolutionUsable());
  ASSERT_TRUE(block.id != nullptr);
  ASSERT_NEAR((tf(j_est.data()) - tf(j.data())).norm(), 0.0, 1e-6);
}

TEST(CeresRobustLoss, null_loss_is_empty) {
  ASSERT_FALSE(static_cast<bool>(ceres_robust_loss(nullptr)));
}

TEST(CeresRobustLoss, huber_weight) {
  ceres::HuberLoss loss{1.0};
  const auto weight = ceres_robust_loss(&loss);
  ASSERT_TRUE(static_cast<bool>(weight));

  // Quadratic region, weight is 1
  ASSERT_NEAR(weight(0.25), 1.0, 1e-12);

  // Linear region, rho'(s) = delta / sqrt(s)
  ASSERT_NEAR(weight(16.0), 0.25, 1e-12);
}

/** Factor that always fails to evaluate */
class FailingFactor : public Factor {
public:
  explicit FailingFactor(double *v)
      : Factor{"FailingFactor", {v}, {ParamBlock::VELOCITY}, 2} {}

  bool eval(double const *const *params,
            double *res,
            double **jacs = nullptr) const override {
    UNUSED(params);
    UNUSED(res);
    UNUSED(jacs);
    return false;
  }
};

TEST(CeresFactor, evaluate_propagates_factor_failure) {
  Vec3 v{1.0, 2.0, 3.0};
  const auto cost =
      CeresFactor::create(std::make_shared<FailingFactor>(v.data()));

  const double *params[1] = {v.data()};
  Vec2 res;
  ASSERT_FALSE(cost->Evaluate(params, res.data(), nullptr));

  Eigen::Matrix<double, 2, 3, Eigen::RowMajor> J;
  double *jacs[1] = {J.data()};
  ASSERT_FALSE(cost->Evaluate(params, res.data(), jacs));
}

TEST(CeresFactor, all_jacobians_null_is_ok) {
  Vec7 i = pose_i();
  Vec7 j = pose_j();
  const auto factor = BetweenFactor::create(i.data(),
                                            j.data(),
                                            Mat4::Identity(),
                                            Mat6::Identity());
  const auto cost = CeresFactor::create(factor);

  const double *params[2] = {i.data(), j.data()};
  Vec6 res, res_nojac;
  double *jacs[2] = {nullptr, nullptr};
  ASSERT_TRUE(cost->Evaluate(params, res.data(), jacs));
  ASSERT_TRUE(cost->Evaluate(params, res_nojac.data(), nullptr));
  ASSERT_NEAR((res - res_nojac).norm(), 0.0, 1e-12);
}

TEST(CeresFactor, pose_jacobian_matches_numerical_through_manifold) {
  Vec7 i = pose_i();
  Vec7 j = pose_j();
  const Mat4 T_ij = tf(i.data()).inverse() * tf(j.data()) *
                    tf(euler321(Vec3{0.02, -0.01, 0.03}), Vec3{0.1, 0.0, -0.1});
  const auto factor =
      BetweenFactor::create(i.data(), j.data(), T_ij, Mat6::Identity());
  const auto cost = CeresFactor::create(factor);
  PoseManifold manifold;

  const double *params[2] = {i.data(), j.data()};
  Vec6 res;
  Eigen::Matrix<double, 6, 7, Eigen::RowMajor> Ji;
  Eigen::Matrix<double, 6, 7, Eigen::RowMajor> Jj;
  double *jacs[2] = {Ji.data(), Jj.data()};
  ASSERT_TRUE(cost->Evaluate(params, res.data(), jacs));

  // J_ambient * PlusJacobian is what Ceres uses, compare to finite differences
  Eigen::Matrix<double, 7, 6, Eigen::RowMajor> P;
  ASSERT_TRUE(manifold.PlusJacobian(j.data(), P.data()));
  const Eigen::Matrix<double, 6, 6> Jj_local = Jj * P;

  const double h = 1e-6;
  Eigen::Matrix<double, 6, 6> Jj_num;
  for (int k = 0; k < 6; ++k) {
    Vec6 dp = Vec6::Zero();
    Vec6 dm = Vec6::Zero();
    dp(k) = h;
    dm(k) = -h;
    Vec7 jp, jm;
    ASSERT_TRUE(manifold.Plus(j.data(), dp.data(), jp.data()));
    ASSERT_TRUE(manifold.Plus(j.data(), dm.data(), jm.data()));

    Vec6 rp, rm;
    const double *pp[2] = {i.data(), jp.data()};
    const double *pm[2] = {i.data(), jm.data()};
    ASSERT_TRUE(cost->Evaluate(pp, rp.data(), nullptr));
    ASSERT_TRUE(cost->Evaluate(pm, rm.data(), nullptr));
    Jj_num.col(k) = (rp - rm) / (2.0 * h);
  }
  ASSERT_NEAR((Jj_local - Jj_num).norm(), 0.0, 1e-4);
}

TEST(CeresRobustLoss, huber_weight_is_continuous_at_threshold) {
  ceres::HuberLoss loss{2.0};
  const auto weight = ceres_robust_loss(&loss);
  const double s = 2.0 * 2.0; // squared norm at the threshold
  ASSERT_NEAR(weight(s - 1e-9), 1.0, 1e-6);
  ASSERT_NEAR(weight(s + 1e-9), 1.0, 1e-6);
}

TEST(CeresRobustLoss, cauchy_weight) {
  ceres::CauchyLoss loss{1.0};
  const auto weight = ceres_robust_loss(&loss);
  ASSERT_TRUE(static_cast<bool>(weight));

  // rho(s) = log(1 + s), rho'(s) = 1 / (1 + s)
  ASSERT_NEAR(weight(0.0), 1.0, 1e-12);
  ASSERT_NEAR(weight(3.0), 0.25, 1e-12);
}

TEST(CeresRobustLoss, trivial_loss_weight_is_one) {
  ceres::TrivialLoss loss;
  const auto weight = ceres_robust_loss(&loss);
  ASSERT_TRUE(static_cast<bool>(weight));
  ASSERT_NEAR(weight(0.1), 1.0, 1e-12);
  ASSERT_NEAR(weight(100.0), 1.0, 1e-12);
}

} // namespace cartesian
