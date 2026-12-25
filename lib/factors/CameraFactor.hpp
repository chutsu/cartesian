#pragma once
#include "../camera/CameraGeometry.hpp"
#include "../core/DataType.hpp"

#include "Factor.hpp"

namespace cartesian {

/**
 * Camera factor, the reprojection of a world point `p_W` into a camera at the
 * body pose `T_WB`, compared to the measured pixel `z`, with the camera model
 * `h`:
 *
 *   T_CiW = inv(T_BCi) * inv(T_WB)
 *   p_Ci  = T_CiW * p_W
 *   e     = sqrt_info * (z - h(intrinsic, p_Ci))
 *
 * where `T_BCi` is the camera extrinsic, the pose of the camera in the body
 * frame. The residual is 2D, in pixels, weighted by the square root
 * information of the pixel covariance. `valid` is false if `p_Ci` does not
 * project into the image, and the residual and Jacobians are zero then. The
 * camera extrinsic and intrinsic are parameters of the factor, they can be
 * held constant.
 *
 * Parameters, in order: T_WB, p_W, T_BCi, intrinsic.
 *
 *     // The point p_W seen at the pixel z from the body pose T_WB
 *     auto factor = CameraFactor::create(cam, T_WB.data(), p_W.data(), z, I2);
 *     double error = 0.0;
 *     if (factor->get_reproj_error(&error)) { // Of the last evaluation [px]
 *       ...
 *     }
 */
struct CameraFactor : Factor {
  using Ptr = std::shared_ptr<CameraFactor>;

  // Config
  CameraGeometry::Ptr camera_geometry;

  // Measurement
  Vec2 z;

  // Noise model
  Mat2 covar;
  Mat2 info;
  Mat2 sqrt_info;

  // Evaluation
  mutable bool valid = true;
  mutable Vec2 residuals;

  /** Constructor */
  CameraFactor(const CameraGeometry::Ptr &camera_geometry,
               const std::vector<double *> &param_ptrs,
               const std::vector<ParamBlock::Type> &param_types,
               const Vec2 &z,
               const Mat2 &covar);

  /** Create the factor of point `p_W` seen at pixel `z` from pose `T_WB` */
  static CameraFactor::Ptr create(const CameraGeometry::Ptr &camera,
                                  double *T_WB,
                                  double *p_W,
                                  const Vec2 &z,
                                  const Mat2 &covar);

  /** Get covariance matrix */
  Mat2 get_covariance_matrix() const;

  /** Get residuals */
  bool get_residuals(Vec2 &r) const;

  /** Get the norm of the reprojection error [px] of the last evaluation */
  bool get_reproj_error(double *error) const;

  /** Evaluate the residual and its Jacobians w.r.t. the minimal parameters */
  bool eval(double const *const *params,
            double *res,
            double **jacs) const override;
};

} // namespace cartesian
