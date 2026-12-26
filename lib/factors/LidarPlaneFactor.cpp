#include "LidarPlaneFactor.hpp"

#include "../core/LinearAlgebra.hpp"
#include "../core/Transform.hpp"

namespace cartesian {

LidarPlaneFactor::LidarPlaneFactor(
    const std::vector<double *> &param_ptrs,
    const std::vector<ParamBlock::Type> &param_types,
    const Vec3 &p_L,
    const double sigma,
    const Vec3 &normal,
    const double offset)
    : Factor{"LidarPlaneFactor", param_ptrs, param_types, 1}, p_L{p_L},
      sigma{sigma}, normal{normal}, offset{offset} {}

LidarPlaneFactor::Ptr
LidarPlaneFactor::create(double *T_C0T0,
                         const CalibTargetGeometry::Ptr &target,
                         const LidarGeometry::Ptr &lidar,
                         const Vec3 &p_L,
                         const double sigma,
                         const Vec3 &normal,
                         const double offset) {
  std::vector<double *> ptrs;
  ptrs.push_back(T_C0T0);                   // Relative pose T_C0T0
  ptrs.push_back(target->extrinsic.data()); // Target extrinsic T_T0Tj
  ptrs.push_back(lidar->extrinsic.data());  // LiDAR extrinsic T_C0L
  ptrs.push_back(&lidar->scale);            // LiDAR scale s

  std::vector<ParamBlock::Type> types;
  types.push_back(ParamBlock::POSE);      // Relative pose T_C0T0
  types.push_back(ParamBlock::EXTRINSIC); // Target extrinsic T_T0Tj
  types.push_back(ParamBlock::EXTRINSIC); // LiDAR extrinsic T_C0L
  types.push_back(ParamBlock::SCALE);     // LiDAR scale s

  const auto &n = normal;
  const double d = offset;
  return std::make_shared<LidarPlaneFactor>(ptrs, types, p_L, sigma, n, d);
}

bool LidarPlaneFactor::eval(double const *const *params,
                            double *res,
                            double **jacs) const {
  // Map parameters out
  const Mat4 T_C0T0 = tf(params[0]);
  const Mat4 T_T0Tj = tf(params[1]);
  const Mat4 T_C0L = tf(params[2]);
  const double s = params[3][0];
  const Vec3 p_Ls = s * p_L;

  // The point in the frames of camera 0, target 0 and target j
  const Mat3 C_C0T0 = tf_rot(T_C0T0);
  const Mat3 C_T0Tj = tf_rot(T_T0Tj);
  const Mat3 C_C0L = tf_rot(T_C0L);
  const Vec3 p_C0 = tf_point(T_C0L, p_Ls);
  const Vec3 p_T0 = tf_point(tf_inv(T_C0T0), p_C0);
  const Vec3 p_Tj = tf_point(tf_inv(T_T0Tj), p_T0);

  // Residual, the distance to the plane n * p = offset of target j, in the
  // units of the LiDAR, divided by the scale: the noise of the points scales
  // with them, the scale would shrink to shrink it
  const double sqrt_info = 1.0 / (s * sigma);
  distance = normal.dot(p_Tj) - offset;
  res[0] = sqrt_info * distance;
  if (jacs == nullptr) {
    return true;
  }

  // Jacobians of the distance w.r.t. p_Tj, with the poses updated by
  // r + dr and C * exp(dalpha)
  const Eigen::Matrix<double, 1, 3> J_d = sqrt_info * normal.transpose();
  const Mat3 C_TjT0 = C_T0Tj.transpose();
  const Mat3 C_TjC0 = C_TjT0 * C_C0T0.transpose();

  // -- Jacobian w.r.t. the relative pose T_C0T0
  if (jacs[0]) {
    Eigen::Map<Mat<1, 6, Eigen::RowMajor>> J(jacs[0]);
    J.block(0, 0, 1, 3) = J_d * -C_TjC0;
    J.block(0, 3, 1, 3) = J_d * C_TjT0 * skew(p_T0);
  }

  // -- Jacobian w.r.t. the target extrinsic T_T0Tj
  if (jacs[1]) {
    Eigen::Map<Mat<1, 6, Eigen::RowMajor>> J(jacs[1]);
    J.block(0, 0, 1, 3) = J_d * -C_TjT0;
    J.block(0, 3, 1, 3) = J_d * skew(p_Tj);
  }

  // -- Jacobian w.r.t. the LiDAR extrinsic T_C0L
  if (jacs[2]) {
    Eigen::Map<Mat<1, 6, Eigen::RowMajor>> J(jacs[2]);
    J.block(0, 0, 1, 3) = J_d * C_TjC0;
    J.block(0, 3, 1, 3) = J_d * C_TjC0 * -C_C0L * skew(p_Ls);
  }

  // -- Jacobian w.r.t. the LiDAR scale s
  if (jacs[3]) {
    Eigen::Map<Mat<1, 1, Eigen::RowMajor>> J(jacs[3]);
    J = J_d * C_TjC0 * C_C0L * p_L;
    J(0, 0) -= res[0] / s;
  }

  return true;
}

} // namespace cartesian
