#pragma once
#include "Factor.hpp"
#include "imu/ImuBiases.hpp"
#include "imu/ImuParams.hpp"
#include "imu/ImuBuffer.hpp"
#include "imu/ImuPreintegrate.hpp"

namespace cartesian {

// Forward declaration
struct ImuFactor;
using ImuFactorPtr = std::shared_ptr<ImuFactor>;

/**
 * Imu preintegration factor between two states `i` and `j`.
 *
 * Preintegrates the imu measurements in `imu_buffer` between the two
 * timestamps (see `propagate`) and constrains the state of `j` w.r.t. `i`.
 * The state is three parameter blocks, the pose `T_WS` (`POSE`), the velocity
 * `v_WS` (`VELOCITY`) and the biases [acc, gyr] (`IMU_BIASES`, see
 * `ImuBiases`), so the parameters are: pose i, velocity i, biases i, pose j,
 * velocity j, biases j.
 *
 * With the states `T_i = (r_i, q_i)`, `v_i`, `b_i = (ba_i, bg_i)` and the same
 * for `j`, the gravity `g` and the preintegration time `Dt`, the residual is
 *
 *   e_r     = C_i' * (r_j - r_i - v_i * Dt + 0.5 * g * Dt^2) - dr
 *   e_v     = C_i' * (v_j - v_i + g * Dt) - dv
 *   e_theta = 2 * vec(inv(dq) * inv(q_i) * q_j)
 *   e_ba    = ba_j - ba_i
 *   e_bg    = bg_j - bg_i
 *   e       = sqrt_info * [e_r, e_v, e_theta, e_ba, e_bg]
 *
 * where `dr`, `dv` and `dq` are the preintegrated relative position, velocity
 * and rotation, corrected to the biases of `i` with the first order model
 * around the biases `ba_`, `bg_` they were preintegrated with, with
 * `dba = ba_i - ba_` and `dbg = bg_i - bg_`
 *
 *   dr = dr_ + dr_dba * dba + dr_dbg * dbg
 *   dv = dv_ + dv_dba * dba + dv_dbg * dbg
 *   dq = dq_ * [1, 0.5 * dq_dbg * dbg]  (small angle, [w, x, y, z])
 *
 * The residual is 15D (position, velocity, rotation, accel bias, gyro bias).
 * `sqrt_info` is the square root of the inverse of the preintegration
 * covariance, with its rotation and velocity blocks swapped to the order of
 * the residual, or what `set_sqrt_info` sets.
 */
struct ImuFactor : Factor {
  // Imu parameters and data
  const ImuParams imu_params;
  const ImuBuffer imu_buffer;

  // Pre-integrate relative position, velocity, rotation and biases
  Quat dq_{1.0, 0.0, 0.0, 0.0}; // Relative rotation
  Vec3 dr_{0.0, 0.0, 0.0};      // Relative position
  Vec3 dv_{0.0, 0.0, 0.0};      // Relative velocity
  Vec3 ba_{0.0, 0.0, 0.0};      // Accel biase at i
  Vec3 bg_{0.0, 0.0, 0.0};      // Gyro biase at i

  double Dt_ = 0.0;              // Preintegration time period [s]
  MatX state_F_ = eye(15);       // State jacobian
  MatX state_P_ = zeros(15, 15); // State covariance
  MatX sqrt_info_ = eye(15, 15); // Square root information

  /** Pre-integrate the imu measurements with ImuPreintegrate */
  void propagate();

  /** Constructor */
  ImuFactor(const std::vector<double *> &param_ptrs,
            const std::vector<ParamBlock::Type> &param_types,
            const ImuParams &imu_params_,
            const ImuBuffer &imu_buffer_);

  /** Manually set square root information */
  void set_sqrt_info(const MatX &sqrt_info);

  /** Return state transition matrix F */
  MatX get_matrix_f() const;

  /** Return state transition matrix P */
  MatX get_matrix_p() const;

  /** Return relative rotation dq */
  Quat get_relative_rotation() const;

  /** Return relative position dr */
  Vec3 get_relative_position() const;

  /** Return relative velocity dv */
  Vec3 get_relative_velocity() const;

  /** Create the factor between the states `i` and `j` */
  static std::shared_ptr<ImuFactor> create(const ImuParams &imu_params_,
                                           const ImuBuffer &imu_buffer_,
                                           double *pose_i,
                                           double *vel_i,
                                           double *bias_i,
                                           double *pose_j,
                                           double *vel_j,
                                           double *bias_j);

  /** Evaluate the residual and its Jacobians w.r.t. the minimal parameters */
  bool eval(double const *const *params,
            double *res,
            double **jacs) const override;
};

} // namespace cartesian
