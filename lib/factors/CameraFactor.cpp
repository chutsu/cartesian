#include "CameraFactor.hpp"

#include "../camera/CameraGeometry.hpp"
#include "../camera/CameraModel.hpp"
#include "../core/LinearAlgebra.hpp"
#include "../core/Transform.hpp"

namespace cartesian {

CameraFactor::CameraFactor(const CameraGeometry::Ptr &camera_geometry,
                           const std::vector<double *> &param_ptrs,
                           const std::vector<ParamBlock::Type> &param_types,
                           const Vec2 &z,
                           const Mat2 &covar)
    : Factor{"CameraFactor", param_ptrs, param_types, 2},
      camera_geometry{camera_geometry}, z{z}, covar{covar},
      info{covar.inverse()}, sqrt_info{info.llt().matrixU()} {}

CameraFactor::Ptr CameraFactor::create(const CameraGeometry::Ptr &camera,
                                       double *T_WB,
                                       double *p_W,
                                       const Vec2 &z,
                                       const Mat2 &covar) {
  std::vector<double *> ptrs;
  ptrs.push_back(T_WB);
  ptrs.push_back(p_W);
  ptrs.push_back(camera->extrinsic.data());
  ptrs.push_back(camera->intrinsic.data());

  std::vector<ParamBlock::Type> types;
  types.push_back(ParamBlock::POSE);
  types.push_back(ParamBlock::POINT);
  types.push_back(ParamBlock::EXTRINSIC);
  const int intrinsic_size = camera->intrinsic.size();
  types.push_back(ParamBlock::intrinsic_type(intrinsic_size));

  return std::make_shared<CameraFactor>(camera, ptrs, types, z, covar);
}

Mat2 CameraFactor::get_covariance_matrix() const { return covar; }

bool CameraFactor::get_residuals(Vec2 &r) const {
  r = residuals;
  return valid;
}

bool CameraFactor::get_reproj_error(double *error) const {
  *error = residuals.norm();
  return valid;
}

bool CameraFactor::eval(double const *const *params,
                        double *res,
                        double **jacs) const {
  // Map parameters out
  const Mat4 T_WB = tf(params[0]);                          // Body pose
  const Vec3 p_W{params[1][0], params[1][1], params[1][2]}; // Point
  const Mat4 T_BCi = tf(params[2]);                         // Camera extrinsic
  const int intrinsic_size = camera_geometry->intrinsic.size();
  Eigen::Map<const VecX> intrinsic(params[3], intrinsic_size);

  // Transform and project point to image plane
  valid = true;
  // -- Transform point from world frame to camera
  const Mat4 T_CiW = T_BCi.inverse() * T_WB.inverse();
  const Vec3 p_Ci = tf_point(T_CiW, p_W);
  // -- Project point from camera frame to image plane
  const auto camera_model = camera_geometry->camera_model;
  const Vec2i resolution = camera_geometry->resolution;
  Vec2 z_hat;
  if (camera_model->project(resolution, intrinsic, p_Ci, z_hat) != 0) {
    valid = false;
  }

  // Residual, zero if the point does not project into the image
  Eigen::Map<Vec2> r(res);
  if (valid) {
    r = sqrt_info * (z - z_hat);
    residuals = z - z_hat;
  } else {
    r.setZero();
    residuals.setZero();
  }

  // Jacobians
  MatX Jhw;
  if (valid) {
    Jhw = -1.0 * sqrt_info * camera_model->project_jacobian(intrinsic, p_Ci);
  }
  if (jacs == nullptr) {
    return true;
  }

  // -- Jacobians w.r.t body pose T_WB
  if (jacs[0]) {
    Eigen::Map<Mat<2, 6, Eigen::RowMajor>> J(jacs[0]);
    J.setZero();

    if (valid) {
      const Mat3 C_WB = tf_rot(T_WB);
      const Mat3 C_CiW = tf_rot(T_BCi.inverse() * T_WB.inverse());
      const Vec3 r_WB = tf_trans(T_WB);
      J.block<2, 3>(0, 0) = Jhw * -C_CiW;
      J.block<2, 3>(0, 3) = Jhw * -C_CiW * skew(p_W - r_WB) * -C_WB;
    }
  }

  // -- Jacobians w.r.t 3D point p_W
  if (jacs[1]) {
    Eigen::Map<Mat<2, 3, Eigen::RowMajor>> J(jacs[1]);
    J.setZero();

    if (valid) {
      const Mat3 C_CiW = tf_rot(T_BCi.inverse() * T_WB.inverse());
      J = Jhw * C_CiW;
    }
  }

  // -- Jacobians w.r.t camera extrinsic T_BCi
  if (jacs[2]) {
    Eigen::Map<Mat<2, 6, Eigen::RowMajor>> J(jacs[2]);
    J.setZero();

    if (valid) {
      const Mat4 T_CiB = T_BCi.inverse();
      const Mat3 C_CiB = tf_rot(T_CiB);
      const Mat3 C_BCi = tf_rot(T_BCi);
      J.block<2, 3>(0, 0) = Jhw * -C_CiB;
      J.block<2, 3>(0, 3) = Jhw * -C_CiB * skew(C_BCi * p_Ci) * -C_BCi;
    }
  }

  // -- Jacobians w.r.t camera intrinsic
  if (jacs[3]) {
    Eigen::Map<MatXRowMajor> J(jacs[3], 2, intrinsic_size);
    J.setZero();

    if (valid) {
      J = -1.0 * sqrt_info * camera_model->params_jacobian(intrinsic, p_Ci);
    }
  }

  return true;
}

} // namespace cartesian
