#pragma once

#include <memory>
#include <string>
#include <vector>

#include "../core/DataType.hpp"
#include "../core/StatusOr.hpp"

namespace cartesian {

/** Check that pixel `z` is inside an image of resolution `res` */
bool in_image(const Vec2i &res, const Vec2 &z);

/**
 * Pixel of the `ray` in a pinhole camera with the fx, fy, cx and cy of the
 * camera parameters `params`. Only valid for rays in front of the camera.
 */
Vec2 pinhole_pixel(const VecX &params, const Vec3 &ray);

/** Camera Model, the interface of the camera projection models */
struct CameraModel {
  using Ptr = std::shared_ptr<CameraModel>;

  virtual ~CameraModel() = default;

  /**
   * Create the camera model of `type`, e.g. "KannalaBrandt4", an error if
   * there is no such model
   */
  static StatusOr<CameraModel::Ptr> create(const std::string &type);

  /** Types of all the camera models, as `create` takes them */
  static std::vector<std::string> types();

  /** Return camera model type, e.g. "Pinhole" */
  virtual std::string type() const = 0;

  /** Number of camera parameters */
  virtual int num_params() const = 0;

  /**
   * Default parameters of a camera of resolution `res`, without distortion.
   * The camera sees the same around the optical axis as a pinhole camera with
   * a 90 degree horizontal field of view, centered in the image.
   */
  virtual VecX default_params(const Vec2i &res) const;

  /** Project `p_C` to `z_hat`, returns 0 if inside the image, else -1 */
  virtual int project(const Vec2i &res,
                      const VecX &params,
                      const Vec3 &p_C,
                      Vec2 &z_hat) const = 0;

  /** Jacobian of the projection w.r.t. the point `p_C` (2x3) */
  virtual MatX project_jacobian(const VecX &params, const Vec3 &p_C) const = 0;

  /** Jacobian of the projection w.r.t. the camera parameters (2xN) */
  virtual MatX params_jacobian(const VecX &params, const Vec3 &p_C) const = 0;

  /**
   * Back project pixel `x` to a ray in the camera frame, of unit length. It
   * can point 90 degrees or more off the optical axis, for the models that see
   * that far (z < 0).
   */
  virtual void back_project(const VecX &params,
                            const Vec2 &x,
                            Vec3 &ray) const = 0;

  /**
   * Undistort pixel `z` to the pixel of a pinhole camera with the same fx, fy,
   * cx and cy. By default `z` is back projected and the ray is projected with
   * the pinhole camera, which is only valid for rays less than 90 degrees off
   * the optical axis.
   */
  virtual Vec2 undistort(const VecX &params, const Vec2 &z) const;
};

} // namespace cartesian
