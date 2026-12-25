#pragma once
#include "../core/DataType.hpp"

#include "CameraModel.hpp"

namespace cartesian {

/**
 * Double Sphere camera model
 *
 * Projects a point onto two unit spheres, whose centers are xi apart along
 * the optical axis, and then onto the image plane as the unified camera model:
 *
 *   d1 = |p_C|
 *   d2 = |[x, y, xi * d1 + z]|
 *   z_hat = [fx * x, fy * y] / (alpha * d2 + (1 - alpha) * (xi * d1 + z))
 *           + [cx, cy]
 *
 * xi = 0 is the unified camera model `UCM`.
 *
 * Parameters: fx, fy, cx, cy, xi, alpha
 *
 * Source:
 *
 * V. Usenko, N. Demmel and D. Cremers. The Double Sphere Camera Model. In
 * Proceedings 2018 International Conference on 3D Vision (3DV), pages
 * 552–560, September 2018
 *
 *     const DoubleSphere model;
 *     VecX params(6);
 *     params << fx, fy, cx, cy, xi, alpha;
 *     Vec2 z;
 *     if (model.project(res, params, p_C, z) == 0) { // In the image
 *       Vec3 ray;
 *       model.back_project(params, z, ray); // Unit ray of the pixel
 *     }
 */
struct DoubleSphere : CameraModel {

  /** Return camera model type, "DoubleSphere" */
  virtual std::string type() const override;

  /** Number of camera parameters, 6 */
  virtual int num_params() const override;

  /** Default parameters of a camera of resolution `res` */
  virtual VecX default_params(const Vec2i &res) const override;

  /**
   * Project point `p_C`. Points up to (and beyond) 90 degrees off the optical
   * axis can be projected, depending on the parameters.
   * @returns 0 if the point projects inside the image, -1 otherwise.
   */
  virtual int project(const Vec2i &res,
                      const VecX &params,
                      const Vec3 &p_C,
                      Vec2 &z_hat) const override;

  /** Jacobian of the projection w.r.t the point (2x3) */
  virtual MatX project_jacobian(const VecX &params,
                                const Vec3 &p_C) const override;

  /** Jacobian of the projection w.r.t the parameters (2x6) */
  virtual MatX params_jacobian(const VecX &params,
                               const Vec3 &p_C) const override;

  /**
   * Back project pixel `x` to a unit ray, which can point 90 degrees or more
   * off the optical axis.
   */
  virtual void back_project(const VecX &params,
                            const Vec2 &x,
                            Vec3 &ray) const override;
};

} // namespace cartesian
