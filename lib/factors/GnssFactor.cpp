#include "GnssFactor.hpp"

namespace cartesian {

GnssFactor::GnssFactor(const std::vector<double *> &param_ptrs,
                       const std::vector<ParamBlock::Type> &param_types,
                       const Vec3 &z_W,
                       const Vec3 &r_BA,
                       const Mat3 &covar)
    : Factor{"GnssFactor", param_ptrs, param_types, 3}, z_W_{z_W}, r_BA_{r_BA},
      covar_{covar}, info_{covar.inverse()}, sqrt_info_{info_.llt().matrixU()} {
}

GnssFactorPtr GnssFactor::create(double *T_WB,
                                 const Vec3 &z_W,
                                 const Vec3 &r_BA,
                                 const Mat3 &covar) {
  const std::vector<double *> param_ptrs{T_WB};
  const std::vector<ParamBlock::Type> param_types{ParamBlock::POSE};
  return std::make_shared<GnssFactor>(param_ptrs,
                                      param_types,
                                      z_W,
                                      r_BA,
                                      covar);
}

Mat3 GnssFactor::get_covariance_matrix() const { return covar_; }

bool GnssFactor::eval(double const *const *params,
                      double *res,
                      double **jacs) const {
  // Position of the antenna in the world frame
  const Mat4 T_WB = tf(params[0]);
  const Mat3 C_WB = tf_rot(T_WB);
  const Vec3 r_WB = tf_trans(T_WB);
  const Vec3 r_WA = r_WB + C_WB * r_BA_;

  // Residual
  Eigen::Map<Vec3> r(res);
  r = sqrt_info_ * (r_WA - z_W_);

  // Jacobian w.r.t. [dr, dalpha] of the pose, with C_WB * exp(dalpha)
  if (jacs != nullptr && jacs[0] != nullptr) {
    Eigen::Map<MatXRowMajor> J(jacs[0], 3, 6);
    J.setZero();
    J.block<3, 3>(0, 0) = sqrt_info_ * Mat3::Identity();
    J.block<3, 3>(0, 3) = sqrt_info_ * -C_WB * skew(r_BA_);
  }

  return true;
}

} // namespace cartesian
