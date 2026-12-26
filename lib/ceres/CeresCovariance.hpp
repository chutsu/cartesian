#pragma once

#include <map>
#include <string>
#include <vector>

#include <ceres/ceres.h>

#include "../core/DataType.hpp"
#include "../core/Status.hpp"

namespace cartesian {

/**
 * Estimates the covariance of parameter blocks of a Ceres problem, from the
 * jacobians at the current value of its parameters, the inverse of the Hessian
 * inv(J^T J). Solve the problem first.
 *
 * The covariance is in the tangent space of the parameters, of the minimal
 * parameters the factors are linearized for, [dr, dalpha] [m, rad] for a pose.
 * The other parameters of the problem are marginalized out, the ones held
 * constant are known exactly. It is right if the noise the factors whiten
 * their residuals with is, else scale it with `variance`, the variance of the
 * whitened residuals, e.g. `SolverSummary::reduced_chi2`.
 *
 *     // The poses T_i and T_j of a solved problem, by name
 *     CeresCovariance estimator;
 *     const CeresCovariance::Params params{{"T_i", T_i.data()},
 *                                          {"T_j", T_j.data()}};
 *     RETURN_IF_ERROR(estimator.estimate(problem, params));
 *
 *     estimator.get_sigma("T_i");                     // [dr, dalpha], 6
 *     estimator.get_covariance("T_i");                // Marginal, 6x6
 *     estimator.get_covariance("T_i", "T_j");         // Cross, 6x6
 *     estimator.get_joint_covariance({"T_j", "T_i"}); // Joint, 12x12
 */
struct CeresCovariance {
  using Params = std::map<std::string, double *>; ///< Parameter blocks by name

  /** Where a parameter block is in the joint covariance */
  struct Block {
    int offset = 0; ///< First row and column
    int size = 0;   ///< Size of the tangent space
  };

  ceres::Covariance::Options options;  ///< Algorithm, threads, robust loss
  std::map<std::string, Block> blocks; ///< Parameter blocks in `covar`
  MatX covar; ///< Joint covariance, in the order of the names

  /**
   * Estimate the joint covariance of the parameter blocks `params`, by name,
   * scaled by `variance`. An error if the problem does not constrain its
   * parameters, their covariance does not exist, or a block is not in the
   * problem, held constant or given twice. After an error there are no
   * covariances, also not the ones of an estimate before.
   */
  Status estimate(ceres::Problem &problem,
                  const Params &params,
                  const double variance = 1.0);

  /** The standard deviations of the parameter `name`, sqrt(diag(covar)) */
  VecX get_sigma(const std::string &name) const;

  /** The marginal covariance of the parameter `name` */
  MatX get_covariance(const std::string &name) const;

  /** The cross covariance, rows of `name_i` and columns of `name_j` */
  MatX get_covariance(const std::string &name_i,
                      const std::string &name_j) const;

  /** The joint covariance of the parameters `names`, in their order */
  MatX get_joint_covariance(const std::vector<std::string> &names) const;

  /** The block of the parameter `name`, which has to be estimated */
  const Block &get_block(const std::string &name) const;
};

} // namespace cartesian
