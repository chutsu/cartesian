#include <cmath>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "ceres/SolverSummary.hpp"

namespace cartesian {

/** The residual of a measurement `z` of `x`, of noise `sigma` */
struct MeanResidual {
  double z;
  double sigma;

  template <typename T>
  bool operator()(const T *const x, T *r) const {
    r[0] = (x[0] - T(z)) / T(sigma);
    return true;
  }
};

/** The residual of a measurement `z` of the sum `x + y` */
struct SumResidual {
  double z;

  template <typename T>
  bool operator()(const T *const x, const T *const y, T *r) const {
    r[0] = x[0] + y[0] - T(z);
    return true;
  }
};

/** Solve `problem` and its summary */
static SolverSummary solve(ceres::Problem &problem) {
  ceres::Solver::Options options;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  return SolverSummary{summary};
}

/**
 * The mean `x` of 100 measurements of noise 0.5, the factors assuming the
 * noise `sigma`, and the sample variance of the measurements
 */
static double setup_mean(ceres::Problem &problem,
                         double &x,
                         const double sigma) {
  const int N = 100;
  std::mt19937 gen(0);
  std::normal_distribution<double> noise(0.0, 0.5);
  std::vector<double> z;
  for (int i = 0; i < N; i++) {
    z.push_back(2.0 + noise(gen));
    using Cost = ceres::AutoDiffCostFunction<MeanResidual, 1, 1>;
    auto cost = new Cost(new MeanResidual{z.back(), sigma});
    problem.AddResidualBlock(cost, nullptr, &x);
  }

  double mean = 0.0;
  for (const double z_i : z) {
    mean += z_i / N;
  }
  double var = 0.0;
  for (const double z_i : z) {
    var += (z_i - mean) * (z_i - mean) / (N - 1);
  }
  return var;
}

TEST(SolverSummary, mean) {
  // With the right noise, the variance of the mean is about sigma^2 / N, and
  // de-whitened, exactly the sample variance / N
  const int N = 100;
  const double sigma = 0.5;
  double x = 0.0;
  ceres::Problem problem;
  const double var = setup_mean(problem, x, sigma);

  SolverSummary summary = solve(problem);
  ASSERT_TRUE(summary.converged);
  ASSERT_TRUE(summary.usable);
  ASSERT_EQ(summary.num_residuals, N);
  ASSERT_EQ(summary.num_params, 1);
  ASSERT_NEAR(summary.reduced_chi2, 1.0, 0.3);

  ASSERT_OK(summary.estimate_covariances(problem, {{"x", &x}}));
  ASSERT_NEAR(summary.covariances.at("x")(0, 0), var / N, 1e-8);
  ASSERT_NEAR(summary.get_sigma("x")(0), sigma / std::sqrt(N), 0.01);
  summary.print(stdout);
}

TEST(SolverSummary, wrong_noise) {
  // Factors that assume 4 times the noise, the variance of the whitened
  // residuals is about 1/16, and the de-whitened covariance is the same
  const int N = 100;
  double x = 0.0;
  ceres::Problem problem;
  const double var = setup_mean(problem, x, 2.0);

  SolverSummary summary = solve(problem);
  ASSERT_NEAR(summary.reduced_chi2, 1.0 / 16.0, 0.03);
  ASSERT_OK(summary.estimate_covariances(problem, {{"x", &x}}));
  ASSERT_NEAR(summary.covariances.at("x")(0, 0), var / N, 1e-8);
}

TEST(SolverSummary, errors) {
  // Only x + y is measured, not x and y
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  ceres::Problem problem;
  using Cost = ceres::AutoDiffCostFunction<SumResidual, 1, 1, 1>;
  problem.AddResidualBlock(new Cost(new SumResidual{1.0}), nullptr, &x, &y);
  SolverSummary summary = solve(problem);
  const auto free = summary.estimate_covariances(problem, {{"x", &x}});
  ASSERT_EQ(free.code, Status::FAILED_PRECONDITION);

  // A parameter not in the problem, and a fixed one
  const auto missing = summary.estimate_covariances(problem, {{"z", &z}});
  ASSERT_EQ(missing.code, Status::INVALID_ARGUMENT);
  problem.SetParameterBlockConstant(&y);
  const auto fixed = summary.estimate_covariances(problem, {{"y", &y}});
  ASSERT_EQ(fixed.code, Status::INVALID_ARGUMENT);

  // With y fixed, x is constrained, and without residuals left over, of the
  // summary of the solve with y free, its covariance is not scaled
  ASSERT_OK(summary.estimate_covariances(problem, {{"x", &x}}));
  ASSERT_NEAR(summary.covariances.at("x")(0, 0), 1.0, 1e-9);
}

} // namespace cartesian
