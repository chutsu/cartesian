#pragma once
#include "Factor.hpp"
#include "camera/CameraGeometry.hpp"

namespace cartesian {

/**
 * Camera factor, the reprojection of a world point `p_W` into a camera at the
 * body pose `T_WB`, compared to the measured pixel `z`. The residual is 2D, in
 * pixels, weighted by the square root information. The camera extrinsic and
 * intrinsic are parameters of the factor, they can be held constant.
 */
class CameraFactor : public Factor {
private:
  // Config
  std::shared_ptr<CameraGeometry> camera_geometry_;

  // Measurement
  Vec2 z_;

  // Noise model
  Mat2 covar_;
  Mat2 info_;
  Mat2 sqrt_info_;

  // Evaluation
  mutable bool valid_ = true;
  mutable Vec2 residuals_;

public:
  /** Constructor */
  CameraFactor(const std::shared_ptr<CameraGeometry> &camera_geometry,
               const std::vector<double *> &param_ptrs,
               const std::vector<ParamBlock::Type> &param_types,
               const Vec2 &z,
               const Mat2 &covar);

  /** Create the factor of point `p_W` seen at pixel `z` from pose `T_WB` */
  static std::shared_ptr<CameraFactor>
  create(const std::shared_ptr<CameraGeometry> &camera,
         double *T_WB,
         double *p_W,
         const Vec2 &z,
         const Mat2 &covar);

  /** Is point reprojection valid? */
  bool valid() const;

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
