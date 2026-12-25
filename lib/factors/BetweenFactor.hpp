#pragma once
#include "../core/DataType.hpp"

#include "Factor.hpp"

namespace cartesian {

/**
 * Between factor
 *
 * A measurement `T_ij` of the pose of frame `j` relative to frame `i`, such as
 * the odometry between two keyframes or a loop closure. With the poses `T_i`
 * and `T_j` the residual is the error of the relative pose, expressed in
 * frame `i`:
 *
 *   e_r = C_i' * (r_j - r_i) - r_ij
 *   e_C = Log(C_ij' * C_i' * C_j)
 *
 * The residual is 6D, [e_r, e_C] in meters and radians, weighted by the square
 * root information. `covar` is the covariance of the measurement in the same
 * order.
 *
 *     // The odometry T_ij between the poses T_i and T_j, x y z qx qy qz qw
 *     const Mat6 covar = 0.01 * Mat6::Identity();
 *     auto factor = BetweenFactor::create(T_i.data(), T_j.data(), T_ij, covar);
 */
struct BetweenFactor : Factor {
  using Ptr = std::shared_ptr<BetweenFactor>;

  // Measurement
  Mat4 T_ij; // Measured pose of frame `j` relative to frame `i`

  // Noise model
  Mat6 covar;     // Covariance of the measurement, [r, C] order
  Mat6 info;      // Information matrix, inverse of the covariance
  Mat6 sqrt_info; // Square root information, used to weight the residual

  /** Constructor */
  BetweenFactor(const std::vector<double *> &param_ptrs,
                const std::vector<ParamBlock::Type> &param_types,
                const Mat4 &T_ij,
                const Mat6 &covar);

  /** Create the factor between the poses `T_i` and `T_j` */
  static BetweenFactor::Ptr
  create(double *T_i, double *T_j, const Mat4 &T_ij, const Mat6 &covar);

  /** Get covariance matrix */
  Mat6 get_covariance_matrix() const;

  /** Evaluate the residual and its Jacobians w.r.t. the minimal parameters */
  bool eval(double const *const *params,
            double *res,
            double **jacs = nullptr) const override;
};

} // namespace cartesian
