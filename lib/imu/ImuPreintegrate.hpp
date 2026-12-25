#pragma once

#include "../core/DataType.hpp"
#include "../core/LinearAlgebra.hpp"

#include "ImuBuffer.hpp"
#include "ImuParams.hpp"

namespace cartesian {

/**
 * The relative motion of IMU measurements between two times, with its jacobians
 * and covariance.
 *
 *     const ImuPreintegrate preint{imu_params, buffer, ba_i, bg_i};
 *
 *     // Pose and velocity at the end of the buffer
 *     Mat4 T_j;
 *     Vec3 v_j;
 *     preint.predict(T_i, v_i, ba_i, bg_i, T_j, v_j);
 *
 *     // The relative motion for new biases, without integrating again
 *     Quat dq;
 *     Vec3 dr, dv;
 *     preint.correct(ba, bg, dq, dr, dv);
 */
struct ImuPreintegrate {
  // Pre-integrate relative position, velocity, rotation and biases
  Quat dq{1.0, 0.0, 0.0, 0.0}; // Relative rotation
  Vec3 dr{0.0, 0.0, 0.0};      // Relative position
  Vec3 dv{0.0, 0.0, 0.0};      // Relative velocity
  Vec3 ba{0.0, 0.0, 0.0};      // Accel biase at i
  Vec3 bg{0.0, 0.0, 0.0};      // Gyro biase at i

  Vec3 g{0.0, 0.0, 0.0}; // Gravity, from the imu parameters

  double Dt = 0.0;              // Preintegration time period [s]
  MatX state_F = eye(15);       // State jacobian
  MatX state_P = zeros(15, 15); // State covariance
  MatX sqrt_info = eye(15, 15); // Square root information

  /**
   * Pre-integrate the imu measurements in `imu_buffer`, linearized around the
   * biases `ba_i` and `bg_i` (the biases at the start of the buffer). The
   * covariance `state_P` is ordered (position, rotation, velocity, accel bias,
   * gyro bias).
   */
  ImuPreintegrate(const ImuParams &imu_params,
                  const ImuBuffer &imu_buffer,
                  const Vec3 &ba_i = Vec3::Zero(),
                  const Vec3 &bg_i = Vec3::Zero());

  /** Jacobians of the relative motion w.r.t. the biases (from `state_F`) */
  Mat3 dr_dba() const;
  Mat3 dr_dbg() const;
  Mat3 dq_dbg() const;
  Mat3 dv_dba() const;
  Mat3 dv_dbg() const;

  /**
   * Correct the relative rotation `dq_c`, position `dr_c` and velocity `dv_c`
   * to first order for the biases `ba_new` and `bg_new`, without
   * re-integrating. Exact when the biases are the linearization point.
   */
  void correct(const Vec3 &ba_new,
               const Vec3 &bg_new,
               Quat &dq_c,
               Vec3 &dr_c,
               Vec3 &dv_c) const;

  /**
   * Predict the pose `T_j` and velocity `v_j` at the end of the period from
   * the pose `T_i`, velocity `v_i` and biases `ba_i`, `bg_i` at the start
   */
  void predict(const Mat4 &T_i,
               const Vec3 &v_i,
               const Vec3 &ba_i,
               const Vec3 &bg_i,
               Mat4 &T_j,
               Vec3 &v_j) const;

  /** Reset */
  void reset();
};

} // namespace cartesian
