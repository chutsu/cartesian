#pragma once
#include <functional>
#include <memory>
#include <vector>

#include <ceres/ceres.h>

#include "../factors/Factor.hpp"

namespace cartesian {

/**
 * Ceres cost function of a `Factor`
 *
 * The factors give the jacobians w.r.t. the minimal parameters, this expands
 * them to the size of the parameters for Ceres. For the pose parameters, whose
 * quaternion has 4 values for 3 degrees of freedom, the extra column is zero
 * and `PoseManifold::PlusJacobian` projects it away.
 *
 * Ceres does not take ownership of the cost function (see the problem
 * options), the caller keeps the `CeresFactor` alive as long as the residual
 * block is in the problem.
 */
class CeresFactor : public ceres::CostFunction {
private:
  FactorPtr factor_;

public:
  /** Constructor */
  explicit CeresFactor(const FactorPtr &factor);

  /** Create the cost function of `factor` */
  static std::shared_ptr<CeresFactor> create(const FactorPtr &factor);

  /** Get the factor */
  const FactorPtr &factor() const;

  /** Get parameter block pointers of the factor */
  std::vector<double *> get_param_ptrs() const;

  /** Ceres solver evaluate */
  bool Evaluate(double const *const *params,
                double *res,
                double **jacs = nullptr) const override;
};

/** Residual block of a factor in a Ceres problem */
struct CeresBlock {
  std::shared_ptr<CeresFactor> cost;
  ceres::ResidualBlockId id = nullptr;
};

/**
 * Add `factor` to `problem` with an optional robust `loss`. The returned cost
 * function has to be kept alive while the residual block is in the problem.
 */
CeresBlock add_factor(ceres::Problem &problem,
                      const FactorPtr &factor,
                      ceres::LossFunction *loss = nullptr);

/** Robust loss of Ceres as the weight function of `MarginalizationFactor` */
RobustLoss ceres_robust_loss(const ceres::LossFunction *loss);

} // namespace cartesian
