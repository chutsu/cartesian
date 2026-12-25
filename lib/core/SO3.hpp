#pragma once

/**
 * SO3: the Lie group of the rotations, its exponential and logarithm maps and
 * jacobians, and the rotation of the hand-eye problem.
 *
 * Contents:
 *
 * - Maps:
 *   - `SO3::log`: Rotation matrix or quaternion to rotation vector
 *   - `SO3::exp`: Rotation vector to rotation matrix
 *
 * - Jacobians:
 *   - `SO3::right_jacobian`: Right jacobian
 *   - `SO3::right_jacobian_inv`: Inverse of the right jacobian
 *
 * - Hand-eye:
 *   - `SO3::solve_handeye`: Rotation X of the hand-eye problem A X = X B
 *
 * Examples:
 *
 *     const Vec3 w = SO3::log(R);      // Axis * angle, angle in [0, pi]
 *     const Vec3 w_q = SO3::log(q);    // Also of quaternions
 *     const Mat3 R_perturbed = R * SO3::exp(dw);
 *     const Mat3 Jr = SO3::right_jacobian(w);
 *
 *     // X of A_k X = X B_k, from the relative poses keyed by timestamp
 *     const Mat3 X = SO3::solve_handeye(A, B);
 */
#include <map>

#include "DataType.hpp"

namespace cartesian {
namespace SO3 {

/*******************************************************************************
 * MAPS
 ******************************************************************************/

/**
 * Logarithm map, rotation matrix `R` to rotation vector `w` (axis * angle)
 *
 * Accurate for small angles and close to pi. The angle is in [0, pi].
 */
Vec3 log(const Mat3 &R);

/**
 * Logarithm map, unit quaternion `q` to rotation vector `w` (axis * angle)
 *
 * `q` and `-q` are the same rotation, the result is the shortest one, the angle
 * is in [0, pi].
 */
Vec3 log(const Quat &q);

/** Exponential map, rotation vector `w` (axis * angle) to rotation matrix */
Mat3 exp(const Vec3 &w);

/*******************************************************************************
 * JACOBIANS
 ******************************************************************************/

/** Right jacobian of SO(3), exp(w + dw) ~ exp(w) exp(Jr(w) dw) */
Mat3 right_jacobian(const Vec3 &w);

/** Inverse of the right jacobian of SO(3) */
Mat3 right_jacobian_inv(const Vec3 &w);

/*******************************************************************************
 * HAND-EYE
 ******************************************************************************/

/**
 * Solve the rotation `X` of the hand-eye problem, A_k X = X B_k
 *
 * `A` and `B` are the relative poses between consecutive measurements of two
 * rigidly attached sensors, keyed by timestamp. Only the timestamps found in
 * both are used. With the rotation vectors a_k = log(A_k) and b_k = log(B_k),
 * a_k = X b_k, which is solved in the least squares sense over all pairs
 * (Kabsch) by the SVD of sum_k a_k b_k'.
 *
 * Only the rotation is solved, the translation is not observable from the
 * rotation vectors.
 */
Mat3 solve_handeye(const std::map<timestamp_t, Mat4> &A,
                   const std::map<timestamp_t, Mat4> &B);

} // namespace SO3
} // namespace cartesian
