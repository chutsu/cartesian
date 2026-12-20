#pragma once
#include "Factor.hpp"

namespace cartesian {

// Forward declaration
class GnssHeadingFactor;
using GnssHeadingFactorPtr = std::shared_ptr<GnssHeadingFactor>;

/**
 * Gnss heading factor
 *
 * A measurement `z` of the heading of the baseline between two gnss antennas,
 * in the world frame. The baseline points along `b_B` in the body frame (the
 * body x axis by default), so with the pose `T_WB` the heading is the angle of
 * the baseline in the world xy plane, counter-clockwise from the world x axis:
 *
 *   d = C_WB * b_B
 *   e = (atan2(d_y, d_x) - z) / sigma,  wrapped to [-pi, pi]
 *
 * The residual is 1D, in radians. `covar` is the variance of the measurement
 * [rad^2]. Only the rotation of the pose is constrained. The heading is not
 * defined for a vertical baseline, `eval` returns false then.
 */
class GnssHeadingFactor : public Factor {
private:
  double z_;         // Measured heading in the world frame [rad]
  Vec3 b_B_;         // Baseline direction in the body frame
  double covar_;     // Measurement variance [rad^2]
  double sqrt_info_; // Square root of the information (weights residual)

public:
  /** Constructor */
  GnssHeadingFactor(const std::vector<double *> &param_ptrs,
                    const std::vector<ParamBlock::Type> &param_types,
                    const double z,
                    const Vec3 &b_B,
                    const double covar);

  /** Create the factor of the body pose `T_WB`, the baseline is along `b_B` */
  static GnssHeadingFactorPtr create(double *T_WB,
                                     const double z,
                                     const Vec3 &b_B = Vec3{1.0, 0.0, 0.0},
                                     const double covar = 1.0);

  /** Get covariance */
  double get_covariance() const;

  /** Evaluate the residual and its Jacobians w.r.t. the minimal parameters */
  bool eval(double const *const *params,
            double *res,
            double **jacs = nullptr) const override;
};

} // namespace cartesian
