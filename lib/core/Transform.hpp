#pragma once

/**
 * Transform: homogeneous transforms, rotations, euler angles and quaternions.
 * The pose parameters are x y z qx qy qz qw, see `tf_vec`.
 *
 * Contents:
 *
 * - Transforms:
 *   - `tf`: Transform of a rotation and translation, or of parameters
 *   - `tf_inv`: Inverse transform
 *   - `tf_vec`: Parameters of a transform, x y z qx qy qz qw
 *   - `tf_rot`: Rotation matrix of a transform
 *   - `tf_quat`: Quaternion of a transform
 *   - `tf_quat_vec`: Quaternion of a transform as w x y z
 *   - `tf_trans`: Translation of a transform
 *   - `tf_point`: Transform a point
 *   - `pose_diff`: Translation and rotation difference of two poses
 *
 * - Perturbations and noise:
 *   - `tf_perturb_rot`: Rotate a transform around one axis
 *   - `tf_perturb_trans`: Translate a transform along one axis
 *   - `tf_perturb`: Perturb a transform randomly
 *   - `add_noise`: Add random noise to a rotation, position or pose
 *
 * - Rotations:
 *   - `rotx`: Frame rotation around x
 *   - `roty`: Frame rotation around y
 *   - `rotz`: Frame rotation around z
 *   - `euler123`: Transpose of `euler321`
 *   - `euler321`: Rotation of roll, pitch and yaw, Rz * Ry * Rx
 *   - `euler2quat`: Quaternion of ZYX euler angles
 *   - `vecs2rot`: Rotation that takes one vector to another
 *   - `rvec2rot`: Rotation of a rotation vector
 *   - `imu_init_attitude`: Initial attitude from accelerometer measurements
 *
 * - Quaternions:
 *   - `quat2euler`: ZYX euler angles of a quaternion
 *   - `quat2rot`: Rotation matrix of a quaternion
 *   - `quat_delta`: Quaternion of a small rotation
 *   - `quat_left`: Left multiplication matrix, w x y z
 *   - `quat_right`: Right multiplication matrix, w x y z
 *   - `quat_lmul`: Left multiplication matrix
 *   - `quat_lmul_xyz`: x y z block of the left multiplication matrix
 *   - `quat_rmul`: Right multiplication matrix
 *   - `quat_rmul_xyz`: x y z block of the right multiplication matrix
 *   - `quat_mat_xyz`: x y z block of a quaternion matrix
 *   - `quat_average`: Average of quaternions
 *
 * Examples:
 *
 *     const Mat4 T = tf(C, r);         // Also of a Quat, or of parameters
 *     const Vec7 params = tf_vec(T);
 *     const Mat3 C_WB = tf_rot(T);     // Also tf_trans(), tf_quat()
 *     const Vec3 p_W = tf_point(T_WB, p_B);
 *     const Mat4 T_BW = tf_inv(T_WB);
 *
 *     // Roll, pitch, yaw: R = Rz(yaw) * Ry(pitch) * Rx(roll)
 *     const Mat3 R = euler321(Vec3{roll, pitch, yaw});
 *     const Quat q = euler2quat(Vec3{roll, pitch, yaw});
 *     const Vec3 euler = quat2euler(q);
 *
 *     const Mat3 C = rvec2rot(axis * angle);
 *     const Quat dq = quat_delta(dalpha); // Small rotation update
 *     const Quat q_mean = quat_average({q0, q1});
 */

#include <vector>

#include "DataType.hpp"
#include "LinearAlgebra.hpp"

namespace cartesian {

/*******************************************************************************
 * TRANSFORMS
 ******************************************************************************/

/**
 * Form a 4x4 homogeneous transformation matrix from a
 * rotation matrix `C` and translation vector `r`.
 */
template <typename T>
Eigen::Matrix<T, 4, 4> tf(const Eigen::Matrix<T, 3, 3> &C,
                          const Eigen::Matrix<T, 3, 1> &r) {
  Eigen::Matrix<T, 4, 4> transform = Eigen::Matrix<T, 4, 4>::Identity();
  transform.block(0, 0, 3, 3) = C;
  transform.block(0, 3, 3, 1) = r;
  return transform;
}

/**
 * Form a 4x4 homogeneous transformation matrix from a pointer to double array
 * containing (translation + rotation) 7 elements: (x, y, z, qx, qy, qz, qw)
 */
Mat4 tf(const double *params);

/**
 * Form a 4x4 homogeneous transformation matrix from a pointer to double array
 * containing (translation + rotation) 7 elements: (x, y, z, qx, qy, qz, qw)
 */
Mat4 tf(const VecX &params);

/**
 * Form a 4x4 homogeneous transformation matrix from a
 * rotation matrix `C` and translation vector `r`.
 */
Mat4 tf(const Mat3 &C, const Vec3 &r);

/**
 * Form a 4x4 homogeneous transformation matrix from a
 * Hamiltonian quaternion `q` and translation vector `r`.
 */
Mat4 tf(const Quat &q, const Vec3 &r);

/**
 * Invert a 4x4 homogeneous transformation matrix
 */
Mat4 tf_inv(const Mat4 &T);

/**
 * Form a 7x1 pose vector
 */
VecX tf_vec(const Mat4 &T = eye(4));

/**
 * Extract rotation from transform
 */
Mat3 tf_rot(const Mat4 &tf);

/**
 * Extract rotation and convert to quaternion from transform
 */
Quat tf_quat(const Mat4 &tf);

/**
 * Extract rotation and convert to quaternion from transform
 */
Vec4 tf_quat_vec(const Mat4 &tf);

/**
 * Extract translation from transform
 */
Vec3 tf_trans(const Mat4 &tf);

/**
 * Transform point `p` with transform `T`.
 */
Vec3 tf_point(const Mat4 &T, const Vec3 &p);

/**
 * Pose difference between pose0 and pose1.
 */
void pose_diff(const double pose0[7],
               const double pose1[7],
               double *dr,
               double *drot);

/*******************************************************************************
 * PERTURBATIONS AND NOISE
 ******************************************************************************/

/**
 * Perturb the rotation element in the tranform `T` by `step_size` at index
 * `i`. Where i = 0 for x-axis, i = 1 for y-axis, and i = 2 for z-axis.
 */
Mat4 tf_perturb_rot(const Mat4 &T, double step_size, const int i);

/**
 * Perturb the translation element in the tranform `T` by `step_size` at index
 * `i`. Where i = 0 for x-axis, i = 1 for y-axis, and i = 2 for z-axis.
 */
Mat4 tf_perturb_trans(const Mat4 &T, double step_size, const int i);

/**
 * Perturb the translation and rotation component.
 */
Mat4 tf_perturb(const Mat4 &T, const double dr, const double drot);

/**
 * Add noise to rotation matrix `rot`, where noise `n` is in degrees.
 */
Mat3 add_noise(const Mat3 &rot, const double n);

/**
 * Add noise to position vector `pos`, where noise `n` is in meters.
 */
Vec3 add_noise(const Vec3 &pos, const double n);

/**
 * Add noise to transform `pose`, where `pos_n` is in meters and `rot_n` is in
 * degrees.
 */
Mat4 add_noise(const Mat4 &pose, const double pos_n, const double rot_n);

/*******************************************************************************
 * ROTATIONS
 ******************************************************************************/

/**
 * Rotation matrix of the frame rotated by `theta` around the x-axis
 * (right-handed), the transpose of the matrix that rotates a vector
 * counter-clockwise.
 * @returns Rotation matrix
 */
Mat3 rotx(const double theta);

/**
 * Rotation matrix of the frame rotated by `theta` around the y-axis
 * (right-handed), the transpose of the matrix that rotates a vector
 * counter-clockwise.
 * @returns Rotation matrix
 */
Mat3 roty(const double theta);

/**
 * Rotation matrix of the frame rotated by `theta` around the z-axis
 * (right-handed), the transpose of the matrix that rotates a vector
 * counter-clockwise.
 * @returns Rotation matrix
 */
Mat3 rotz(const double theta);

/**
 * Convert euler sequence 123 to rotation matrix R
 * This function assumes we are performing a body fixed intrinsic rotation.
 *
 * Source:
 *
 *     Kuipers, Jack B. Quaternions and Rotation Sequences: A Primer with
 *     Applications to Orbits, Aerospace, and Virtual Reality. Princeton, N.J:
 *     Princeton University Press, 1999. Print.
 *
 *     Page 86.
 *
 * @returns Rotation matrix
 */
Mat3 euler123(const Vec3 &euler);

/**
 * Convert euler sequence 321 to rotation matrix R
 * This function assumes we are performing a body fixed intrinsic rotation.
 *
 * Source:
 *
 *     Kuipers, Jack B. Quaternions and Rotation Sequences: A Primer with
 *     Applications to Orbits, Aerospace, and Virtual Reality. Princeton, N.J:
 *     Princeton University Press, 1999. Print.
 *
 *     Page 86.
 *
 * @returns Rotation matrix
 */
Mat3 euler321(const Vec3 &euler);

/**
 * Convert roll, pitch and yaw to quaternion.
 */
Quat euler2quat(const Vec3 &euler);

/**
 * Convert rotation vectors to rotation matrix using measured acceleration
 * `a_m` from an IMU and gravity vector `g`.
 */
Mat3 vecs2rot(const Vec3 &a_m, const Vec3 &g);

/**
 * Convert rotation vector `rvec` to rotation matrix.
 */
Mat3 rvec2rot(const Vec3 &rvec, const double eps = 1e-5);

/**
 * Initialize attitude using IMU gyroscope `w_m` and accelerometer `a_m`
 * measurements. The calculated attitude outputted into to `C_WS`. Note: this
 * function does not calculate initial yaw angle in the world frame. Only the
 * roll, and pitch are inferred from IMU measurements.
 */
void imu_init_attitude(const Vec3s w_m,
                       const Vec3s a_m,
                       Mat3 &C_WS,
                       const size_t buffer_size = 50);

/*******************************************************************************
 * QUATERNIONS
 ******************************************************************************/

/**
 * Convert quaternion to euler angles.
 */
Vec3 quat2euler(const Quat &q);

/**
 * Convert quaternion to rotation matrix.
 */
Mat3 quat2rot(const Quat &q);

/**
 * Convert small angle euler angle to quaternion.
 */
Quat quat_delta(const Vec3 &dalpha);

/**
 * Left quaternion product matrix
 */
Mat4 quat_left(const Quat &q);

/**
 * Right quaternion product matrix
 */
Mat4 quat_right(const Quat &q);

/**
 * Return left quaternion product matrix.
 */
Mat4 quat_lmul(const Quat &q);

/**
 * Return left quaternion product matrix (but only for x, y, z components).
 */
Mat3 quat_lmul_xyz(const Quat &q);

/**
 * Return right quaternion product matrix.
 */
Mat4 quat_rmul(const Quat &q);

/**
 * Return right quaternion product matrix (but only for x, y, z components).
 */
Mat3 quat_rmul_xyz(const Quat &q);

/**
 * Return only the x, y, z, components of a quaternion matrix.
 */
Mat3 quat_mat_xyz(const Mat4 &Q);

/**
 * Average quaternion
 */
Eigen::Quaterniond
quat_average(const std::vector<Eigen::Quaterniond> &quaternions);

} // namespace cartesian
