#pragma once
#include <memory>
#include <set>

#include "../core/DataType.hpp"

#include "Factor.hpp"
#include "ParamBlock.hpp"

namespace cartesian {

/**
 * Marginalization prior factor
 *
 * Marginalizes the parameters `marg_params` out of `factors` with the Schur
 * complement of their Gauss-Newton Hessian, and keeps the result as a
 * linearized prior on the parameters that remain:
 *
 *   e(x) = r0 + J0 * dx
 *
 * where `dx` is the difference of the remaining parameters from their value at
 * the time of marginalization (the linearization point, first estimate
 * jacobians). The factors can be removed from the problem afterwards, the
 * prior replaces them. A prior can be marginalized again as one of the factors
 * of the next one, to slide a window over a long sequence.
 *
 * Parameters in `fixed_params` are constants of the problem, they are left out
 * of the Hessian and of the prior. `losses` are the robust losses of the
 * factors (empty for none), empty for none at all. They are applied as
 * iteratively reweighted least squares, at the linearization point, so that an
 * outlier does not get the full weight of a quadratic in the prior.
 *
 *     // Marginalize the parameters of the oldest frame out of its factors,
 *     // into a prior on the parameters they share with the rest of the problem
 *     auto prior = MarginalizationFactor::create(factors, marg_params);
 *     add_factor(problem, prior);
 */
struct MarginalizationFactor : Factor {
  using Ptr = std::shared_ptr<MarginalizationFactor>;

  std::vector<int> offsets; // Offset of each parameter in the tangent space
  std::vector<VecX> x0;     // Linearization point of the parameters
  VecX r0;                  // Linearized residuals at x0
  MatX J0;                  // Linearized jacobians at x0

  MarginalizationFactor(const std::vector<double *> &param_ptrs,
                        const std::vector<ParamBlock::Type> &param_types,
                        const std::vector<int> &offsets,
                        const std::vector<VecX> &x0,
                        const VecX &r0,
                        const MatX &J0);

  /** Difference of the parameters from the linearization point */
  VecX delta_chi(double const *const *params) const;

  /**
   * Marginalize `marg_params` out of `factors`. Returns nullptr if there is
   * nothing left to put a prior on.
   */
  static MarginalizationFactor::Ptr
  create(const Factor::Ptrs &factors,
         const std::vector<double *> &marg_params,
         const std::set<double *> &fixed_params = {},
         const std::vector<RobustLoss> &losses = {});

  /** Size of the prior, the dimension of the tangent space of the parameters */
  int size() const { return static_cast<int>(r0.size()); }

  /** Evaluate the prior and its jacobians w.r.t. the minimal parameters */
  bool eval(double const *const *params,
            double *res,
            double **jacs = nullptr) const override;
};

} // namespace cartesian
