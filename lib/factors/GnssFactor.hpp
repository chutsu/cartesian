#pragma once
#include "../core/DataType.hpp"

#include "Factor.hpp"

namespace cartesian {

/**
 * Gnss position factor
 *
 * A measurement `z_W` of the position of the gnss antenna in the world frame.
 * The antenna sits at `r_BA` in the body frame (the lever arm), so the factor
 * constrains the pose `T_WB`:
 *
 *   e = sqrt_info * (r_WB + C_WB * r_BA - z_W)
 *
 * The residual is 3D, in meters. `covar` is the covariance of the measurement
 * in the world frame.
 */
class GnssFactor : public Factor {
public:
  using Ptr = std::shared_ptr<GnssFactor>;

private:
  Vec3 z_W_;       // Measured antenna position in the world frame [m]
  Vec3 r_BA_;      // Antenna position in the body frame (lever arm) [m]
  Mat3 covar_;     // Measurement covariance in the world frame
  Mat3 info_;      // Information matrix (inverse of covariance)
  Mat3 sqrt_info_; // Square root of the information matrix (weights residual)

public:
  /** Constructor */
  GnssFactor(const std::vector<double *> &param_ptrs,
             const std::vector<ParamBlock::Type> &param_types,
             const Vec3 &z_W,
             const Vec3 &r_BA,
             const Mat3 &covar);

  /** Create the factor of the body pose `T_WB`, the antenna is at `r_BA` */
  static GnssFactor::Ptr create(double *T_WB,
                                const Vec3 &z_W,
                                const Vec3 &r_BA = Vec3::Zero(),
                                const Mat3 &covar = Mat3::Identity());

  /** Get covariance matrix */
  Mat3 get_covariance_matrix() const;

  /** Evaluate the residual and its Jacobians w.r.t. the minimal parameters */
  bool eval(double const *const *params,
            double *res,
            double **jacs = nullptr) const override;
};

} // namespace cartesian
