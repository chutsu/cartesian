#pragma once

/**
 * BrownConrady5: the radial-tangential distortion of 5 coefficients, and the
 * pinhole camera model with it.
 *
 * Contents:
 *
 * - Radial-tangential distortion:
 *   - `radtan5_distort`: Distort a normalized point, k1, k2, k3, p1, p2
 *   - `radtan5_undistort`: Undistort a normalized point
 *   - `radtan5_point_jacobian`: Jacobian w.r.t. the point
 *   - `radtan5_params_jacobian`: Jacobian w.r.t. the distortion
 *
 * - Camera model:
 *   - `BrownConrady5`: Pinhole with radial-tangential distortion
 *
 * Examples:
 *
 *     VecX dist(5);
 *     dist << k1, k2, k3, p1, p2;
 *     const Vec2 p_d = radtan5_distort(dist, p);     // Normalized point p
 *     const Vec2 p_u = radtan5_undistort(dist, p_d); // p again
 */

#include <string>

#include "../core/DataType.hpp"

#include "CameraModel.hpp"

namespace cartesian {

/*******************************************************************************
 * RADIAL-TANGENTIAL DISTORTION
 ******************************************************************************/

/** Distort normalized point `p` with radial-tangential k1, k2, k3, p1, p2 */
Vec2 radtan5_distort(const VecX &dist_params, const Vec2 &p);

/** Undistort distorted normalized point `p0`, inverse of `radtan5_distort` */
Vec2 radtan5_undistort(const VecX &dist_params, const Vec2 &p0);

/** Jacobian of `radtan5_distort` w.r.t. the normalized point `p` (2x2) */
Mat2 radtan5_point_jacobian(const VecX &dist_params, const Vec2 &p);

/** Jacobian of `radtan5_distort` w.r.t. k1, k2, k3, p1, p2 (2x5) */
MatX radtan5_params_jacobian(const Vec2 &p);

/*******************************************************************************
 * CAMERA MODEL
 ******************************************************************************/

/**
 * Brown-Conrady Camera Model with three radial distortion coefficients
 *
 * A pinhole camera with radial-tangential distortion, the radial distortion
 * is 1 + k1 * r^2 + k2 * r^4 + k3 * r^6. The radial coefficients come before
 * the tangential ones, unlike OpenCV, which orders them k1, k2, p1, p2, k3.
 * k3 = 0 is `BrownConrady4`.
 *
 * Parameters: fx, fy, cx, cy, k1, k2, k3, p1, p2
 *
 * Source:
 *
 *   Brown, D., 1966. Decentering distortion of lenses. Photogrammetric
 *   engineering, 32(3), pp.444-462.
 *
 *   Conrady, A.E., 1919. Decentred lens-systems. Monthly notices of the
 *   royal astronomical society, 79(5), pp.384-390.
 *
 *     const BrownConrady5 model;
 *     VecX params(9);
 *     params << fx, fy, cx, cy, k1, k2, k3, p1, p2;
 *     Vec2 z;
 *     if (model.project(res, params, p_C, z) == 0) { // In the image
 *       Vec3 ray;
 *       model.back_project(params, z, ray); // Unit ray of the pixel
 *     }
 */
struct BrownConrady5 : CameraModel {

  /** Return camera model type, "BrownConrady5" */
  virtual std::string type() const override;

  /** Number of camera parameters, 9 */
  virtual int num_params() const override;

  /** Project `p_C` to `z_hat`, returns 0 if in front and in image, else -1 */
  virtual int project(const Vec2i &res,
                      const VecX &params,
                      const Vec3 &p_C,
                      Vec2 &z_hat) const override;

  /** Jacobian of the projection w.r.t. the point `p_C` (2x3) */
  virtual MatX project_jacobian(const VecX &params,
                                const Vec3 &p_C) const override;

  /** Jacobian of the projection w.r.t. the parameters (2x9) */
  virtual MatX params_jacobian(const VecX &params,
                               const Vec3 &p_C) const override;

  /** Back project pixel `x` to a unit ray */
  virtual void back_project(const VecX &params,
                            const Vec2 &x,
                            Vec3 &ray) const override;
};

} // namespace cartesian
