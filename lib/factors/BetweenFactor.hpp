#pragma once
#include "Factor.hpp"

namespace cartesian {

// Forward declaration
class BetweenFactor;
using BetweenFactorPtr = std::shared_ptr<BetweenFactor>;

/**
 * Between factor
 *
 * A measurement `T_ij` of the pose of frame `j` relative to frame `i`, such as
 * the odometry between two keyframes or a loop closure. With the poses `T_WBi`
 * and `T_WBj` the residual is the error of the relative pose, expressed in
 * frame `i`:
 *
 *   e_r = C_i' * (r_j - r_i) - r_ij
 *   e_C = Log(C_ij' * C_i' * C_j)
 *
 * The residual is 6D, [e_r, e_C] in meters and radians, weighted by the square
 * root information. `covar` is the covariance of the measurement in the same
 * order.
 */
class BetweenFactor : public Factor {
private:
  Mat4 T_ij_;
  Mat6 covar_;
  Mat6 info_;
  Mat6 sqrt_info_;

public:
  /** Constructor */
  BetweenFactor(const std::vector<double *> &param_ptrs,
                const std::vector<ParamBlock::Type> &param_types,
                const Mat4 &T_ij,
                const Mat6 &covar);

  /** Create the factor between the poses `T_WBi` and `T_WBj` */
  static BetweenFactorPtr create(double *T_WBi,
                                 double *T_WBj,
                                 const Mat4 &T_ij,
                                 const Mat6 &covar = Mat6::Identity());

  /** Get covariance matrix */
  Mat6 get_covariance_matrix() const;

  /** Evaluate the residual and its Jacobians w.r.t. the minimal parameters */
  bool eval(double const *const *params,
            double *res,
            double **jacs = nullptr) const override;
};

} // namespace cartesian
