#include "BetweenFactor.hpp"

#include "../core/LinearAlgebra.hpp"
#include "../core/SO3.hpp"
#include "../core/Transform.hpp"

namespace cartesian {

BetweenFactor::BetweenFactor(const std::vector<double *> &param_ptrs,
                             const std::vector<ParamBlock::Type> &param_types,
                             const Mat4 &T_ij,
                             const Mat6 &covar)
    : Factor{"BetweenFactor", param_ptrs, param_types, 6}, T_ij_{T_ij},
      covar_{covar}, info_{covar.inverse()}, sqrt_info_{info_.llt().matrixU()} {
}

BetweenFactor::Ptr BetweenFactor::create(double *T_i,
                                         double *T_j,
                                         const Mat4 &T_ij,
                                         const Mat6 &covar) {
  const std::vector<double *> param_ptrs{T_i, T_j};
  const auto pose = ParamBlock::POSE;
  const std::vector<ParamBlock::Type> param_types{pose, pose};

  return std::make_shared<BetweenFactor>(param_ptrs, param_types, T_ij, covar);
}

Mat6 BetweenFactor::get_covariance_matrix() const { return covar_; }

bool BetweenFactor::eval(double const *const *params,
                         double *res,
                         double **jacs) const {
  // Poses and measurement
  const Mat4 T_i = tf(params[0]);
  const Mat4 T_j = tf(params[1]);
  const Mat3 C_i = tf_rot(T_i);
  const Mat3 C_j = tf_rot(T_j);
  const Mat3 C_ij = tf_rot(T_ij_);
  const Vec3 r_ij = tf_trans(T_ij_);

  // Residual
  const Vec3 r_pred = C_i.transpose() * (tf_trans(T_j) - tf_trans(T_i));
  const Vec3 e_r = r_pred - r_ij;
  const Vec3 e_C = SO3::log(C_ij.transpose() * C_i.transpose() * C_j);
  Vec6 e;
  e << e_r, e_C;
  Eigen::Map<Vec6> r(res);
  r = sqrt_info_ * e;

  // Jacobians w.r.t. [dr, dalpha] of the poses, with C * exp(dalpha)
  if (jacs != nullptr) {
    const Mat3 Jr_inv = SO3::right_jacobian_inv(e_C);
    if (jacs[0] != nullptr) {
      Mat6 J = Mat6::Zero();
      J.block<3, 3>(0, 0) = -C_i.transpose();
      J.block<3, 3>(0, 3) = skew(r_pred);
      J.block<3, 3>(3, 3) = -Jr_inv * C_j.transpose() * C_i;
      Eigen::Map<MatXRowMajor>(jacs[0], 6, 6) = sqrt_info_ * J;
    }
    if (jacs[1] != nullptr) {
      Mat6 J = Mat6::Zero();
      J.block<3, 3>(0, 0) = C_i.transpose();
      J.block<3, 3>(3, 3) = Jr_inv;
      Eigen::Map<MatXRowMajor>(jacs[1], 6, 6) = sqrt_info_ * J;
    }
  }

  return true;
}

} // namespace cartesian
