#pragma once

/**
 * CeresFactor: the Ceres cost function of a `Factor`, and the robust losses of
 * Ceres as weights.
 *
 * Contents:
 *
 * - Cost function:
 *   - `CeresFactor`: Ceres cost function of a factor
 *
 * - Robust loss:
 *   - `ceres_robust_loss`: Ceres loss as a weight of MarginalizationFactor
 *
 * Examples:
 *
 *     // Keep the cost function alive while its residual block is in a problem
 *     const auto cost = CeresFactor::create(factor);
 *     const auto params = cost->get_param_ptrs();
 *     problem.AddResidualBlock(cost.get(), nullptr, params);
 */

#include <functional>
#include <memory>
#include <vector>

#include <ceres/ceres.h>

#include "../factors/Factor.hpp"

namespace cartesian {

/*******************************************************************************
 * COST FUNCTION
 ******************************************************************************/

/**
 * Ceres cost function of a `Factor`
 *
 * The factors give the jacobians w.r.t. the minimal parameters, this expands
 * them to the size of the parameters for Ceres. For the pose parameters, whose
 * quaternion has 4 values for 3 degrees of freedom, the extra column is zero
 * and `PoseManifold::PlusJacobian` projects it away.
 *
 * Ceres does not take ownership of the cost function (see the problem options),
 * the caller keeps the `CeresFactor` alive as long as the residual block is in
 * the problem.
 *
 *     // Keep the cost function alive while its residual block is in a problem
 *     const auto cost = CeresFactor::create(factor);
 *     problem.AddResidualBlock(cost.get(), nullptr, cost->get_param_ptrs());
 */
struct CeresFactor : ceres::CostFunction {
  using Ptr = std::shared_ptr<CeresFactor>;

  Factor::Ptr factor;

  /** Constructor */
  explicit CeresFactor(const Factor::Ptr &factor);

  /** Create the cost function of `factor` */
  static CeresFactor::Ptr create(const Factor::Ptr &factor);

  /** Get parameter block pointers of the factor */
  std::vector<double *> get_param_ptrs() const;

  /** Ceres solver evaluate */
  bool Evaluate(double const *const *params,
                double *res,
                double **jacs = nullptr) const override;
};

/*******************************************************************************
 * ROBUST LOSS
 ******************************************************************************/

/** Robust loss of Ceres as the weight function of `MarginalizationFactor` */
RobustLoss ceres_robust_loss(const ceres::LossFunction *loss);

} // namespace cartesian
