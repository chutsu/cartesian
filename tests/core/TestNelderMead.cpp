#include <gtest/gtest.h>

#include "core/NelderMead.hpp"

namespace cartesian {

TEST(NelderMead, parabola) {
  // The minimum of a parabola at [1, 2]
  const Vec2 x_min{1.0, 2.0};
  auto f = [&](const VecX &x) { return (x - x_min).squaredNorm(); };
  NelderMead solver;
  solver.max_evals = 500;
  const auto summary = solver.minimize(f, Vec2::Zero(), Vec2{0.5, 0.5});
  ASSERT_NEAR((summary.x - x_min).norm(), 0.0, 1e-4);
  ASSERT_DOUBLE_EQ(summary.f_min, f(summary.x));
  ASSERT_TRUE(summary.converged);
  ASSERT_LE(summary.num_evals, solver.max_evals);
}

TEST(NelderMead, rosenbrock) {
  // The curved valley of the Rosenbrock function, its minimum at [1, 1]
  auto f = [](const VecX &x) {
    const double a = 1.0 - x(0);
    const double b = x(1) - x(0) * x(0);
    return a * a + 100.0 * b * b;
  };
  NelderMead solver;
  solver.max_evals = 2000;
  const VecX x = solver.minimize(f, Vec2{-1.2, 1.0}, Vec2{0.1, 0.1}).x;
  ASSERT_NEAR(x(0), 1.0, 1e-3);
  ASSERT_NEAR(x(1), 1.0, 1e-3);
}

TEST(NelderMead, coefficients) {
  // Other coefficients in their ranges also find the minimum of a parabola
  const Vec2 x_min{1.0, 2.0};
  auto f = [&](const VecX &x) { return (x - x_min).squaredNorm(); };
  NelderMead solver;
  solver.max_evals = 1000;
  solver.alpha = 1.5;
  solver.gamma = 3.0;
  solver.rho = 0.25;
  solver.sigma = 0.75;
  const auto summary = solver.minimize(f, Vec2::Zero(), Vec2{0.5, 0.5});
  ASSERT_TRUE(summary.converged);

  // Less closely, the strong contraction collapses the simplex early, its
  // values within ftol about 3e-4 from the minimum
  ASSERT_NEAR((summary.x - x_min).norm(), 0.0, 1e-3);
}

TEST(NelderMead, adaptive) {
  // A quadratic in 10 dimensions with axes of different scales, its minimum
  // at [1, ..., 1], with the coefficients of Gao and Han for n = 10
  const int n = 10;
  auto f = [&](const VecX &x) {
    double cost = 0.0;
    for (int i = 0; i < n; i++) {
      cost += (i + 1) * (x(i) - 1.0) * (x(i) - 1.0);
    }
    return cost;
  };
  NelderMead solver;
  solver.max_evals = 20000;
  solver.adaptive = true;
  const VecX x0 = VecX::Zero(n);
  const auto summary = solver.minimize(f, x0, VecX::Constant(n, 0.5));
  ASSERT_TRUE(summary.converged);
  ASSERT_NEAR((summary.x - VecX::Ones(n)).norm(), 0.0, 1e-3);

  // In 1 dimension, the coefficients of Nelder and Mead
  auto g = [](const VecX &x) { return (x(0) - 3.0) * (x(0) - 3.0); };
  const VecX x = solver.minimize(g, VecX::Zero(1), VecX::Ones(1)).x;
  ASSERT_NEAR(x(0), 3.0, 1e-4);
}

TEST(NelderMead, bad_coefficients) {
  // Coefficients out of their ranges are a bug
  auto f = [](const VecX &x) { return x.squaredNorm(); };
  const Vec2 x0{1.0, 1.0};
  const Vec2 steps{0.1, 0.1};
  NelderMead solver;
  solver.gamma = 0.5;
  EXPECT_DEATH(solver.minimize(f, x0, steps), "gamma");
  solver.gamma = 2.0;
  solver.rho = 1.0;
  EXPECT_DEATH(solver.minimize(f, x0, steps), "rho");
  solver.rho = 0.5;
  solver.sigma = 0.0;
  EXPECT_DEATH(solver.minimize(f, x0, steps), "sigma");
}

TEST(NelderMead, max_evals) {
  // Stops after `max_evals` evaluations, n + 1 for the first simplex
  int evals = 0;
  auto f = [&](const VecX &x) {
    evals++;
    return x.squaredNorm();
  };
  NelderMead solver;
  solver.max_evals = 4;
  const VecX x0 = Vec3{1.0, 1.0, 1.0};
  const auto summary = solver.minimize(f, x0, Vec3{0.1, 0.1, 0.1});
  ASSERT_EQ(evals, 4);
  ASSERT_EQ(summary.num_evals, 4);
  ASSERT_FALSE(summary.converged);
  ASSERT_LE(summary.f_min, x0.squaredNorm()); // The best of the first simplex
}

} // namespace cartesian
