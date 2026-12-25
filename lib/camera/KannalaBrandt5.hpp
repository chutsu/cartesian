#pragma once
#include <string>

#include "../core/DataType.hpp"

#include "CameraModel.hpp"

namespace cartesian {

/**
 * Kannala-Brandt Camera Model with five distortion coefficients
 *
 * An equidistant fisheye camera, a point at the angle th off the optical axis
 * projects to the distorted radius
 *
 *   th_d = th * (1 + k1 * th^2 + k2 * th^4 + k3 * th^6 + k4 * th^8
 *                  + k5 * th^10)
 *
 * k5 = 0 is `KannalaBrandt4`. Projection and back projection are computed
 * from the angle off the optical axis, so rays 90 degrees or more off the
 * optical axis are supported (the back projected ray is a unit vector).
 * `undistort()` is only valid for rays less than 90 degrees off the optical
 * axis.
 *
 * Parameters: fx, fy, cx, cy, k1, k2, k3, k4, k5
 *
 * Source:
 *
 *   Kannala, J. and Brandt, S.S., 2006. A generic camera model and calibration
 *   method for conventional, wide-angle, and fish-eye lenses. IEEE transactions
 *   on pattern analysis and machine intelligence, 28(8), pp.1335-1340.
 *
 *     const KannalaBrandt5 model;
 *     VecX params(9);
 *     params << fx, fy, cx, cy, k1, k2, k3, k4, k5;
 *     Vec2 z;
 *     if (model.project(res, params, p_C, z) == 0) { // In the image
 *       Vec3 ray;
 *       model.back_project(params, z, ray); // Unit ray of the pixel
 *     }
 */
struct KannalaBrandt5 : CameraModel {

  /** Return camera model type, "KannalaBrandt5" */
  virtual std::string type() const override;

  /** Number of camera parameters, 9 */
  virtual int num_params() const override;

  /** Project `p_C` to `z_hat`, returns 0 if inside the image, else -1 */
  virtual int project(const Vec2i &res,
                      const VecX &params,
                      const Vec3 &p_C,
                      Vec2 &z_hat) const override;

  /** Jacobian of the projection w.r.t. the point `p_C` (2x3) */
  virtual MatX project_jacobian(const VecX &params,
                                const Vec3 &p_C) const override;

  /** Jacobian of the projection w.r.t. fx, fy, cx, cy, k1..k5 (2x9) */
  virtual MatX params_jacobian(const VecX &params,
                               const Vec3 &p_C) const override;

  /** Back project pixel `x` to a unit ray, can be 90 deg or more off axis */
  virtual void back_project(const VecX &params,
                            const Vec2 &x,
                            Vec3 &ray) const override;
};

} // namespace cartesian
