#pragma once
#include "../core/DataType.hpp"

#include "CameraModel.hpp"

namespace cartesian {

/**
 * Mei4 camera model
 *
 * The unified projection model with radial-tangential distortion. Projects a
 * point onto the unit sphere, and then onto the image plane from a point `xi`
 * above the center of the sphere, which covers pinhole (xi = 0), fisheye and
 * catadioptric cameras (xi = 1 is a stereographic projection). The projected
 * point is distorted with radial-tangential distortion. Without distortion it
 * is `UCM`, with alpha = xi / (1 + xi) and the focal lengths divided by
 * (1 + xi). Known as `omni` in Kalibr and `omnidir` in OpenCV.
 *
 * Parameters: fx, fy, cx, cy, xi, k1, k2, p1, p2
 *
 * Source:
 *
 * C. Mei and P. Rives. Single view point omnidirectional
 * camera calibration from planar grids. In Proceedings 2007
 * IEEE International Conference on Robotics and Automation,
 * pages 3945–3950, April 2007
 *
 *     const Mei4 model;
 *     VecX params(9);
 *     params << fx, fy, cx, cy, xi, k1, k2, p1, p2;
 *     Vec2 z;
 *     if (model.project(res, params, p_C, z) == 0) { // In the image
 *       Vec3 ray;
 *       model.back_project(params, z, ray); // Unit ray of the pixel
 *     }
 */
struct Mei4 : CameraModel {

  /** Return camera model type, "Mei4" */
  virtual std::string type() const override;

  /** Number of camera parameters, 9 */
  virtual int num_params() const override;

  /** Default parameters of a camera of resolution `res` */
  virtual VecX default_params(const Vec2i &res) const override;

  /**
   * Project point `p_C`. Points up to (and beyond) 90 degrees off the optical
   * axis can be projected, depending on xi.
   * @returns 0 if the point projects inside the image, -1 otherwise.
   */
  virtual int project(const Vec2i &res,
                      const VecX &params,
                      const Vec3 &p_C,
                      Vec2 &z_hat) const override;

  /** Jacobian of the projection w.r.t the point (2x3) */
  virtual MatX project_jacobian(const VecX &params,
                                const Vec3 &p_C) const override;

  /** Jacobian of the projection w.r.t the parameters (2x9) */
  virtual MatX params_jacobian(const VecX &params,
                               const Vec3 &p_C) const override;

  /**
   * Back project pixel `x` to a unit ray. Unlike the other camera models, the
   * ray is a unit vector, and can point 90 degrees or more off the optical
   * axis.
   */
  virtual void back_project(const VecX &params,
                            const Vec2 &x,
                            Vec3 &ray) const override;
};

} // namespace cartesian
