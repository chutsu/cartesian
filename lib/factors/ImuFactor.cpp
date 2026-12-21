#include "ImuFactor.hpp"

#include "../core/Transform.hpp"

namespace cartesian {

void ImuFactor::propagate() {
  // Pre-integrate around the biases of the first state
  Eigen::Map<const VecX> bias_i(param_ptrs[2], 6);
  const Vec3 ba_i{bias_i[0], bias_i[1], bias_i[2]};
  const Vec3 bg_i{bias_i[3], bias_i[4], bias_i[5]};
  const ImuPreintegrate pint{imu_params, imu_buffer, ba_i, bg_i};

  dq = pint.dq;
  dr = pint.dr;
  dv = pint.dv;
  ba = pint.ba;
  bg = pint.bg;
  Dt = pint.Dt;
  state_F = pint.state_F;
  state_P = pint.state_P;

  // The covariance is ordered like F and G (position, rotation, velocity,
  // accel bias, gyro bias), but the residual is ordered (position, velocity,
  // rotation, accel bias, gyro bias). Swap the rotation and velocity blocks
  // before inverting, so the square root information whitens the residual.
  MatX P = state_P;
  P.block<3, 15>(3, 0).swap(P.block<3, 15>(6, 0)); // Swap rows
  P.block<15, 3>(0, 3).swap(P.block<15, 3>(0, 6)); // Swap columns
  sqrt_info = P.inverse().llt().matrixU();
}

ImuFactor::ImuFactor(const std::vector<double *> &param_ptrs,
                     const std::vector<ParamBlock::Type> &param_types,
                     const ImuParams &imu_params,
                     const ImuBuffer &imu_buffer)
    : Factor{"ImuFactor", param_ptrs, param_types, 15}, imu_params{imu_params},
      imu_buffer{imu_buffer} {
  assert(imu_params.acc_noise_density > 0);
  assert(imu_params.gyr_noise_density > 0);
  assert(imu_params.bias_walk_acc > 0);
  assert(imu_params.bias_walk_gyr > 0);
  assert(imu_params.g.norm() > 0);
  propagate();
}

void ImuFactor::set_sqrt_info(const MatX &sqrt_info) {
  this->sqrt_info = sqrt_info;
}

MatX ImuFactor::get_matrix_f() const { return state_F; }

MatX ImuFactor::get_matrix_p() const { return state_P; }

Quat ImuFactor::get_relative_rotation() const { return dq; }

Vec3 ImuFactor::get_relative_position() const { return dr; }

Vec3 ImuFactor::get_relative_velocity() const { return dv; }

ImuFactor::Ptr ImuFactor::create(const ImuParams &imu_params,
                                 const ImuBuffer &imu_buffer,
                                 double *pose_i,
                                 double *vel_i,
                                 double *ba_i,
                                 double *bg_i,
                                 double *pose_j,
                                 double *vel_j,
                                 double *ba_j,
                                 double *bg_j) {
  std::vector<double *> ptrs{pose_i, vel_i, ba_i, bg_i};
  ptrs.insert(ptrs.end(), {pose_j, vel_j, ba_j, bg_j});

  const auto pose = ParamBlock::POSE;
  const auto vel = ParamBlock::VELOCITY;
  const auto ba = ParamBlock::BIAS_ACC;
  const auto bg = ParamBlock::BIAS_GYR;
  std::vector<ParamBlock::Type> types{pose, vel, ba, bg, pose, vel, ba, bg};

  return std::make_shared<ImuFactor>(ptrs, types, imu_params, imu_buffer);
}

bool ImuFactor::eval(double const *const *params,
                     double *res,
                     double **jacs) const {
  // Map parameters out
  const Mat4 T_i = tf(params[0]);
  Eigen::Map<const Vec3> v_i(params[1]);
  Eigen::Map<const Vec3> ba_i(params[2]);
  Eigen::Map<const Vec3> bg_i(params[3]);
  const Mat4 T_j = tf(params[4]);
  Eigen::Map<const Vec3> v_j(params[5]);
  Eigen::Map<const Vec3> ba_j(params[6]);
  Eigen::Map<const Vec3> bg_j(params[7]);

  const Quat &q_i = tf_quat(T_i);
  const Mat3 &C_i = tf_rot(T_i);
  const Vec3 &r_i = tf_trans(T_i);

  const Quat &q_j = tf_quat(T_j);
  const Mat3 &C_j = tf_rot(T_j);
  const Vec3 &r_j = tf_trans(T_j);

  // Correct the relative position, velocity and orientation
  // -- Extract jacobians from error-state jacobian
  const Mat3 &dr_dba = state_F.block<3, 3>(0, 9);
  const Mat3 &dr_dbg = state_F.block<3, 3>(0, 12);
  const Mat3 &dq_dbg = state_F.block<3, 3>(3, 12);
  const Mat3 &dv_dba = state_F.block<3, 3>(6, 9);
  const Mat3 &dv_dbg = state_F.block<3, 3>(6, 12);
  const Vec3 &dba = ba_i - ba;
  const Vec3 &dbg = bg_i - bg;
  const Vec3 &dhtheta = 0.5 * (dq_dbg * dbg);
  const Quat dq_theta{1.0, dhtheta.x(), dhtheta.y(), dhtheta.z()};

  // -- Correct the relative position, velocity and rotation
  const auto dr_c = dr + dr_dba * dba + dr_dbg * dbg;
  const auto dv_c = dv + dv_dba * dba + dv_dbg * dbg;
  const auto dq_c = dq * dq_theta;

  // Form residuals
  const double Dt_sq = Dt * Dt;
  const Vec3 &g = imu_params.g;
  const Mat3 &C_iT = C_i.transpose();
  const Quat &dq_inv = dq_c.inverse();
  const Quat &qi_inv = q_i.inverse();

  const Vec3 &dr_est = C_iT * ((r_j - r_i) - (v_i * Dt) + (0.5 * g * Dt_sq));
  const Vec3 &dv_est = C_iT * ((v_j - v_i) + (g * Dt));
  const Quat &dq_est = qi_inv * q_j;

  const Vec3 &err_pos = dr_est - dr_c;
  const Vec3 &err_vel = dv_est - dv_c;
  const Vec3 &err_rot = 2.0 * (dq_inv * dq_est).vec();
  const Vec3 &err_ba = ba_j - ba_i;
  const Vec3 &err_bg = bg_j - bg_i;

  Eigen::Map<VecX> r(res, 15);
  r.segment(0, 3) = err_pos;
  r.segment(3, 3) = err_vel;
  r.segment(6, 3) = err_rot;
  r.segment(9, 3) = err_ba;
  r.segment(12, 3) = err_bg;
  r = sqrt_info * r;

  // Form Jacobians
  if (jacs == nullptr) {
    return true;
  }

  // Jacobian w.r.t pose i
  if (jacs[0]) {
    const Quat q_ji{C_j.transpose() * C_i};
    const Mat4 q_left_dq_right = quat_left(q_ji) * quat_right(dq_c);
    const Mat3 dtheta_dCi = -(q_left_dq_right).block<3, 3>(1, 1);

    Eigen::Map<Mat<15, 6, Eigen::RowMajor>> J(jacs[0]);
    J.setZero();
    J.block<3, 3>(0, 0) = -C_iT;        // dr w.r.t r_i
    J.block<3, 3>(0, 3) = skew(dr_est); // dr w.r.t C_i
    J.block<3, 3>(3, 3) = skew(dv_est); // dv w.r.t C_i
    J.block<3, 3>(6, 3) = dtheta_dCi;   // dtheta w.r.t C_i
    J = sqrt_info * J;
  }

  // Jacobian w.r.t velocity i
  if (jacs[1]) {
    Eigen::Map<Mat<15, 3, Eigen::RowMajor>> J(jacs[1]);
    J.setZero();
    J.block<3, 3>(0, 0) = -C_i.transpose() * Dt; // dr w.r.t v_i
    J.block<3, 3>(3, 0) = -C_i.transpose();      // dv w.r.t v_i
    J = sqrt_info * J;
  }

  // Jacobian w.r.t accelerometer bias i
  if (jacs[2]) {
    Eigen::Map<Mat<15, 3, Eigen::RowMajor>> J(jacs[2]);
    J.setZero();
    J.block<3, 3>(0, 0) = -dr_dba; // dr w.r.t ba
    J.block<3, 3>(3, 0) = -dv_dba; // dv w.r.t ba
    J.block<3, 3>(9, 0) = -eye(3);
    J = sqrt_info * J;
  }

  // Jacobian w.r.t gyroscope bias i
  if (jacs[3]) {
    const Quat dq_ji{C_j.transpose() * C_i * dq_c.toRotationMatrix()};
    const Mat3 dQ_left_xyz = quat_left(dq_ji).block<3, 3>(1, 1);

    Eigen::Map<Mat<15, 3, Eigen::RowMajor>> J(jacs[3]);
    J.setZero();
    J.block<3, 3>(0, 0) = -dr_dbg;               // dr w.r.t bg
    J.block<3, 3>(3, 0) = -dv_dbg;               // dv w.r.t bg
    J.block<3, 3>(6, 0) = -dQ_left_xyz * dq_dbg; // dtheta w.r.t bg
    J.block<3, 3>(12, 0) = -eye(3);
    J = sqrt_info * J;
  }

  // Jacobian w.r.t. pose j
  if (jacs[4]) {
    const Quat error_rot = dq_c.inverse() * (q_i.inverse() * q_j);
    const Mat3 dtheta_dCj = quat_left(error_rot).block<3, 3>(1, 1);

    Eigen::Map<Mat<15, 6, Eigen::RowMajor>> J(jacs[4]);
    J.setZero();
    J.block<3, 3>(0, 0) = C_i.transpose(); // dr w.r.t r_j
    J.block<3, 3>(6, 3) = dtheta_dCj;      // dtheta w.r.t C_j
    J = sqrt_info * J;
  }

  // Jacobian w.r.t. velocity j
  if (jacs[5]) {
    Eigen::Map<Mat<15, 3, Eigen::RowMajor>> J(jacs[5]);
    J.setZero();
    J.block<3, 3>(3, 0) = C_i.transpose(); // dv w.r.t v_j
    J = sqrt_info * J;
  }

  // Jacobian w.r.t. accelerometer bias j
  if (jacs[6]) {
    Eigen::Map<Mat<15, 3, Eigen::RowMajor>> J(jacs[6]);
    J.setZero();
    J.block<3, 3>(9, 0) = eye(3);
    J = sqrt_info * J;
  }

  // Jacobian w.r.t. gyroscope bias j
  if (jacs[7]) {
    Eigen::Map<Mat<15, 3, Eigen::RowMajor>> J(jacs[7]);
    J.setZero();
    J.block<3, 3>(12, 0) = eye(3);
    J = sqrt_info * J;
  }

  return true;
}

} // namespace cartesian
