#include "GnssFactor.hpp"

#include <cmath>

#include "../core/Geometry.hpp"
#include "../core/LinearAlgebra.hpp"
#include "../core/Transform.hpp"

namespace cartesian {

GnssFactor::GnssFactor(const std::vector<double *> &param_ptrs,
                       const std::vector<ParamBlock::Type> &param_types,
                       const Vec3 &z_W,
                       const double z_h,
                       const Vec3 &r_BA,
                       const Vec3 &b_B,
                       const Mat4 &covar)
    : Factor{"GnssFactor", param_ptrs, param_types, 4}, z_W{z_W}, z_h{z_h},
      r_BA{r_BA}, b_B{b_B}, covar{covar}, info{covar.inverse()},
      sqrt_info{info.llt().matrixU()} {}

GnssFactor::Ptr GnssFactor::create(double *T_WB,
                                   const Vec3 &z_W,
                                   const double z_h,
                                   const Vec3 &r_BA,
                                   const Vec3 &b_B,
                                   const Mat4 &covar) {
  const std::vector<double *> ptrs{T_WB};
  const std::vector<ParamBlock::Type> types{ParamBlock::POSE};
  return std::make_shared<GnssFactor>(ptrs, types, z_W, z_h, r_BA, b_B, covar);
}

Mat4 GnssFactor::get_covariance_matrix() const { return covar; }

bool GnssFactor::eval(double const *const *params,
                      double *res,
                      double **jacs) const {
  // Position of the antenna and the baseline in the world frame
  const Mat4 T_WB = tf(params[0]);
  const Mat3 C_WB = tf_rot(T_WB);
  const Vec3 r_WB = tf_trans(T_WB);
  const Vec3 r_WA = r_WB + C_WB * r_BA;
  const Vec3 d = C_WB * b_B;
  const double dxy2 = d.x() * d.x() + d.y() * d.y();
  if (dxy2 < 1e-12) {
    return false; // Heading of a vertical baseline is not defined
  }

  // Residual
  Vec4 e;
  e.head<3>() = r_WA - z_W;
  e(3) = wrap_pi(std::atan2(d.y(), d.x()) - z_h);
  Eigen::Map<Vec4> r(res);
  r = sqrt_info * e;

  // Jacobian w.r.t. [dr, dalpha] of the pose, with C_WB * exp(dalpha), where
  // dd = -C_WB * skew(b_B) * dalpha and dheading = [-d_y, d_x, 0] / dxy2 * dd
  if (jacs != nullptr && jacs[0] != nullptr) {
    const Eigen::Matrix<double, 1, 3> dh_dd{-d.y() / dxy2, d.x() / dxy2, 0.0};
    Eigen::Matrix<double, 4, 6> J_e = Eigen::Matrix<double, 4, 6>::Zero();
    J_e.block<3, 3>(0, 0) = Mat3::Identity();
    J_e.block<3, 3>(0, 3) = -C_WB * skew(r_BA);
    J_e.block<1, 3>(3, 3) = dh_dd * (-C_WB * skew(b_B));

    Eigen::Map<MatXRowMajor> J(jacs[0], 4, 6);
    J = sqrt_info * J_e;
  }

  return true;
}

} // namespace cartesian
