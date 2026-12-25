#pragma once

/**
 * SE3: the Lie group of the poses, its exponential and logarithm maps,
 * adjoint and jacobians. Tangent vectors are xi = [rho, phi], translation
 * first.
 *
 * Contents:
 *
 * - Maps:
 *   - `SE3::log`: Pose to tangent vector [rho, phi]
 *   - `SE3::exp`: Tangent vector [rho, phi] to pose
 *   - `SE3::adjoint`: Adjoint of a pose
 *
 * - Jacobians:
 *   - `SE3::left_jacobian`: Left jacobian
 *   - `SE3::left_jacobian_inv`: Inverse of the left jacobian
 *   - `SE3::right_jacobian`: Right jacobian
 *   - `SE3::right_jacobian_inv`: Inverse of the right jacobian
 *
 * Examples:
 *
 *     const Vec6 xi = SE3::log(T);
 *     const Mat4 T_perturbed = SE3::exp(dxi) * T;
 *     const Mat<6, 6> Ad = SE3::adjoint(T); // Ad(T) exp(xi) = exp(Ad xi) T
 *     const Mat<6, 6> Jr = SE3::right_jacobian(xi);
 */
#include "DataType.hpp"

namespace cartesian {
namespace SE3 {

/*******************************************************************************
 * MAPS
 ******************************************************************************/

/**
 * Tangent vectors are ordered translation first, `xi = [rho, phi]`, where
 * `rho` is the translational and `phi` the rotational part. The same ordering
 * as the pose perturbation used in the error terms.
 */

/** Logarithm map, transform T to tangent vector xi = [rho, phi] */
Vec6 log(const Mat4 &T);

/** Exponential map, tangent vector xi = [rho, phi] to transform T */
Mat4 exp(const Vec6 &xi);

/** Adjoint of transform T, Ad(T) exp(xi) = exp(Ad(T) xi) T */
Mat<6, 6> adjoint(const Mat4 &T);

/*******************************************************************************
 * JACOBIANS
 ******************************************************************************/

/** Left jacobian of SE(3) */
Mat<6, 6> left_jacobian(const Vec6 &xi);

/** Inverse of the left jacobian of SE(3) */
Mat<6, 6> left_jacobian_inv(const Vec6 &xi);

/** Right jacobian of SE(3), exp(xi + dxi) ~ exp(xi) exp(Jr(xi) dxi) */
Mat<6, 6> right_jacobian(const Vec6 &xi);

/** Inverse of the right jacobian of SE(3) */
Mat<6, 6> right_jacobian_inv(const Vec6 &xi);

} // namespace SE3
} // namespace cartesian
