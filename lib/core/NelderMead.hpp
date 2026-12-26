#pragma once

#include <functional>

#include "DataType.hpp"

namespace cartesian {

/**
 * Minimizes a function over R^n without its derivatives, with the simplex
 * method of Nelder and Mead [1]. The first simplex is the start `x0` plus each
 * of `steps` along its axis. Each iteration replaces the worst vertex with a
 * point on the line from it through the centroid of the others, reflected by
 * `alpha`, expanded by `gamma` or contracted by `rho`, or else shrinks the
 * simplex towards the best vertex by `sigma`. The defaults are the ones of
 * [1], the `adaptive` coefficients of [2] depend on n and work better in
 * higher dimensions. It stops after `max_evals` evaluations of the function,
 * or when the values of the simplex are within `ftol` of each other,
 * `converged`, and returns a `Summary` of the best vertex.
 *
 * References:
 *
 * [1] J. A. Nelder and R. Mead, "A Simplex Method for Function Minimization",
 *     The Computer Journal, 7(4), pp. 308-313, 1965.
 * [2] F. Gao and L. Han, "Implementing the Nelder-Mead simplex algorithm with
 *     adaptive parameters", Computational Optimization and Applications,
 *     51(1), pp. 259-277, 2012.
 * [3] J. C. Lagarias, J. A. Reeds, M. H. Wright and P. E. Wright,
 *     "Convergence Properties of the Nelder-Mead Simplex Method in Low
 *     Dimensions", SIAM Journal on Optimization, 9(1), pp. 112-147, 1998,
 *     the steps and the ranges of the coefficients.
 *
 *     // The minimum of a parabola at [1, 2], from [0, 0] with steps of 0.5
 *     auto f = [](const VecX &x) { return (x - Vec2{1, 2}).squaredNorm(); };
 *     NelderMead solver;
 *     solver.max_evals = 500;
 *     const auto summary = solver.minimize(f, Vec2::Zero(), Vec2{0.5, 0.5});
 *     summary.x;         // [1, 2]
 *     summary.f_min;     // f(x), 0
 *     summary.converged; // true, the simplex within ftol
 *
 *     // The coefficients of [2] for the dimension of x0
 *     solver.adaptive = true;
 */
struct NelderMead {
  using CostFunction = std::function<double(const VecX &)>; ///< Cost of x

  /** The result of `minimize` */
  struct Summary {
    VecX x;                 ///< The best vertex
    double f_min = 0.0;     ///< Its value
    int num_evals = 0;      ///< Evaluations of the function
    bool converged = false; ///< The values within `ftol`, not `max_evals`
  };

  // Settings
  // -- Stopping
  int max_evals = 1000; ///< Max evaluations of the function
  double ftol = 1e-10;  ///< Spread of the values of the simplex to stop
  // -- Coefficients, of [1] by default
  double alpha = 1.0;    ///< Reflection, alpha > 0
  double gamma = 2.0;    ///< Expansion, gamma > 1 and gamma > alpha
  double rho = 0.5;      ///< Contraction, 0 < rho < 1
  double sigma = 0.5;    ///< Shrink, 0 < sigma < 1
  bool adaptive = false; ///< The coefficients of [2] for n >= 2 instead

  /**
   * Minimize `f` from `x0`, the first simplex `x0` plus each of `steps`.
   * Coefficients out of their ranges are a bug of the caller, fatal.
   */
  Summary minimize(const CostFunction &f,
                   const VecX &x0,
                   const VecX &steps) const;
};

} // namespace cartesian
