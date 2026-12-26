#pragma once

#include <cstdio>
#include <map>
#include <string>

#include <ceres/ceres.h>

#include "../core/DataType.hpp"
#include "../core/Status.hpp"

#include "CeresCovariance.hpp"

namespace cartesian {

/**
 * The summary of a solve: how the solver ended, the costs, and the
 * estimated uncertainty of the parameters of interest, e.g. of a
 * calibration, their covariance from the jacobians at the solution.
 *
 * The covariance is in the tangent space of a parameter, of the minimal
 * parameters the factors are linearized for, [dr, dalpha] [m, rad] for a
 * pose, and conditioned on the parameters held constant. The factors whiten
 * their residuals with the noise they assume, the covariance of the whitened
 * problem, inv(J^T J), is right if that noise is. It is de-whitened, scaled
 * by `reduced_chi2`, the variance of the whitened residuals: near 1 the noise
 * is right, larger it is larger than the factors assume, and the covariance
 * grows with it. Without residuals left over, as many as the parameters, it
 * is not scaled, nor if `scale` is false, for factors whose noise is already
 * estimated from their residuals.
 *
 *     ceres::Solver::Summary ceres_summary;
 *     ceres::Solve(options, &problem, &ceres_summary);
 *     SolverSummary summary{ceres_summary};
 *
 *     // The uncertainty of the parameters of interest, by name
 *     const SolverSummary::Params params{{"lidar0", extrinsic.data()}};
 *     RETURN_IF_ERROR(summary.estimate_covariances(problem, params));
 *     const VecX sigma = summary.get_sigma("lidar0"); // [dr, dalpha]
 *     summary.print(stdout);
 */
struct SolverSummary {
  using Params = CeresCovariance::Params; ///< Parameter blocks by name

  // Solver
  bool converged = false;  ///< Converged, within the tolerances
  bool usable = false;     ///< The solution is usable
  std::string message;     ///< Why the solver stopped
  int num_iterations = 0;  ///< Number of iterations
  int num_residuals = 0;   ///< Number of residuals
  int num_params = 0;      ///< Number of free minimal parameters
  double initial_cost = 0; ///< Cost before, 0.5 * |r|^2
  double final_cost = 0;   ///< Cost after
  double time = 0;         ///< Time of the solve [s]
  double reduced_chi2 = 0; ///< Variance, 2 * cost / (residuals - params)

  // Uncertainty
  std::map<std::string, MatX> covariances; ///< Tangent space, by name

  SolverSummary() = default;

  /** The summary of a Ceres solve */
  SolverSummary(const ceres::Solver::Summary &summary);

  /**
   * Estimate the covariances of the parameter blocks `params`, by name, at
   * the solution of `problem`, scaled by `reduced_chi2` if `scale`. An error
   * if the problem does not constrain them, their covariance does not exist,
   * or a block is not in the problem, held constant or given twice. Use
   * `CeresCovariance` for the covariances between the parameters
   */
  Status estimate_covariances(ceres::Problem &problem,
                              const Params &params,
                              const bool scale = true);

  /** The standard deviations of the parameter `name`, sqrt(diag(covar)) */
  VecX get_sigma(const std::string &name) const;

  /** Print the summary, and the standard deviations of the parameters */
  void print(FILE *fp) const;
};

} // namespace cartesian
