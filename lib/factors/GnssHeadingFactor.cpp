#include "GnssHeadingFactor.hpp"

namespace cartesian {

GnssHeadingFactor::GnssHeadingFactor(
    const std::vector<double *> &param_ptrs,
    const std::vector<ParamBlock::Type> &param_types,
    const double z,
    const Vec3 &b_B,
    const double covar)
    : Factor{"GnssHeadingFactor", param_ptrs, param_types, 1}, z_{z}, b_B_{b_B},
      covar_{covar}, sqrt_info_{1.0 / std::sqrt(covar)} {}

GnssHeadingFactorPtr GnssHeadingFactor::create(double *T_WB,
                                               const double z,
                                               const Vec3 &b_B,
                                               const double covar) {
  const std::vector<double *> param_ptrs{T_WB};
  const std::vector<ParamBlock::Type> param_types{ParamBlock::POSE};
  return std::make_shared<GnssHeadingFactor>(param_ptrs,
                                             param_types,
                                             z,
                                             b_B,
                                             covar);
}

double GnssHeadingFactor::get_covariance() const { return covar_; }

bool GnssHeadingFactor::eval(double const *const *params,
                             double *res,
                             double **jacs) const {
  // Baseline in the world frame
  const Mat3 C_WB = tf_rot(tf(params[0]));
  const Vec3 d = C_WB * b_B_;
  const double dxy2 = d.x() * d.x() + d.y() * d.y();
  if (dxy2 < 1e-12) {
    return false; // Heading of a vertical baseline is not defined
  }

  // Residual
  res[0] = sqrt_info_ * wrap_pi(std::atan2(d.y(), d.x()) - z_);

  // Jacobian w.r.t. [dr, dalpha] of the pose, with C_WB * exp(dalpha), where
  // dd = -C_WB * skew(b_B) * dalpha and dheading = [-d_y, d_x, 0] / dxy2 * dd
  if (jacs != nullptr && jacs[0] != nullptr) {
    Eigen::Map<MatXRowMajor> J(jacs[0], 1, 6);
    const Eigen::Matrix<double, 1, 3> dh_dd{-d.y() / dxy2, d.x() / dxy2, 0.0};
    J.setZero();
    J.block<1, 3>(0, 3) = sqrt_info_ * dh_dd * (-C_WB * skew(b_B_));
  }

  return true;
}

} // namespace cartesian
