#pragma once
#include "../core/DataType.hpp"
#include "../core/LinearAlgebra.hpp"

#include "imu/ImuBiases.hpp"
#include "imu/ImuBuffer.hpp"
#include "imu/ImuParams.hpp"
#include "imu/ImuPreintegrate.hpp"
#include "Factor.hpp"

namespace cartesian {

/**
 * Imu preintegration factor between two states `i` and `j`.
 *
 * Preintegrates the imu measurements in `imu_buffer` between the two
 * timestamps (see `propagate`) and constrains the state of `j` w.r.t. `i`.
 * The state is four parameter blocks, the pose `T_WS` (`POSE`), the velocity
 * `v_WS` (`VELOCITY`), the accelerometer bias `ba` (`BIAS_ACC`) and the
 * gyroscope bias `bg` (`BIAS_GYR`, see `ImuBiases`), so the parameters are:
 * pose i, velocity i, ba i, bg i, pose j, velocity j, ba j, bg j.
 *
 * With the states `T_i = (r_i, q_i)`, `v_i`, `ba_i`, `bg_i` and the same
 * for `j`, the gravity `g` and the preintegration time `Dt`, the residual is
 *
 *   e_r     = C_i' * (r_j - r_i - v_i * Dt + 0.5 * g * Dt^2) - dr_c
 *   e_v     = C_i' * (v_j - v_i + g * Dt) - dv_c
 *   e_theta = 2 * vec(inv(dq_c) * inv(q_i) * q_j)
 *   e_ba    = ba_j - ba_i
 *   e_bg    = bg_j - bg_i
 *   e       = sqrt_info * [e_r, e_v, e_theta, e_ba, e_bg]
 *
 * where `dr_c`, `dv_c` and `dq_c` are the preintegrated relative position
 * `dr`, velocity `dv` and rotation `dq`, corrected to the biases of `i` with
 * the first order model around the biases `ba`, `bg` they were preintegrated
 * with, with `dba = ba_i - ba` and `dbg = bg_i - bg`
 *
 *   dr_c = dr + dr_dba * dba + dr_dbg * dbg
 *   dv_c = dv + dv_dba * dba + dv_dbg * dbg
 *   dq_c = dq * [1, 0.5 * dq_dbg * dbg]  (small angle, [w, x, y, z])
 *
 * The residual is 15D (position, velocity, rotation, accel bias, gyro bias).
 * `sqrt_info` is the square root of the inverse of the preintegration
 * covariance, with its rotation and velocity blocks swapped to the order of
 * the residual, or what `set_sqrt_info` sets.
 *
 *     // The IMU measurements between the states i and j
 *     const ImuBuffer buffer = imu_buffer.extract(ts_i, ts_j);
 *     auto factor = ImuFactor::create(imu_params, buffer,
 *                                     pose_i, vel_i, ba_i, bg_i,
 *                                     pose_j, vel_j, ba_j, bg_j);
 */
struct ImuFactor : Factor {
  using Ptr = std::shared_ptr<ImuFactor>;

  // Imu parameters and data
  const ImuParams imu_params;
  const ImuBuffer imu_buffer;

  // Pre-integrate relative position, velocity, rotation and biases
  Quat dq{1.0, 0.0, 0.0, 0.0}; // Relative rotation
  Vec3 dr{0.0, 0.0, 0.0};      // Relative position
  Vec3 dv{0.0, 0.0, 0.0};      // Relative velocity
  Vec3 ba{0.0, 0.0, 0.0};      // Accel biase at i
  Vec3 bg{0.0, 0.0, 0.0};      // Gyro biase at i

  double Dt = 0.0;              // Preintegration time period [s]
  MatX state_F = eye(15);       // State jacobian
  MatX state_P = zeros(15, 15); // State covariance
  MatX sqrt_info = eye(15, 15); // Square root information

  /** Pre-integrate the imu measurements with ImuPreintegrate */
  void propagate();

  /** Constructor */
  ImuFactor(const std::vector<double *> &param_ptrs,
            const std::vector<ParamBlock::Type> &param_types,
            const ImuParams &imu_params,
            const ImuBuffer &imu_buffer);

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
  static ImuFactor::Ptr create(const ImuParams &imu_params,
                               const ImuBuffer &imu_buffer,
                               double *pose_i,
                               double *vel_i,
                               double *ba_i,
                               double *bg_i,
                               double *pose_j,
                               double *vel_j,
                               double *ba_j,
                               double *bg_j);

  /** Evaluate the residual and its Jacobians w.r.t. the minimal parameters */
  bool eval(double const *const *params,
            double *res,
            double **jacs) const override;
};

} // namespace cartesian
