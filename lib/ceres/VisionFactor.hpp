#pragma once
#include "ResidualBlock.hpp"
#include "camera/CameraGeometry.hpp"

namespace cartesian {

/**
 * Vision factor, the reprojection of a world point `p_W` into a camera at the
 * body pose `T_WB`, compared to the measured pixel `z`. The residual is 2D, in
 * pixels, weighted by the square root information. The camera extrinsic and
 * intrinsic are parameters of the factor, they can be held constant.
 */
class VisionFactor : public ResidualBlock {
private:
  std::shared_ptr<CameraGeometry> camera_geometry_;
  Vec2 z_;
  Mat2 covar_;
  Mat2 info_;
  Mat2 sqrt_info_;
  mutable bool valid_ = true;
  mutable Vec2 residuals_;

public:
  /** Constructor */
  VisionFactor(const std::shared_ptr<CameraGeometry> &camera_geometry,
               const std::vector<double *> &param_ptrs,
               const std::vector<ParamBlock::Type> &param_types,
               const Vec2 &z,
               const Mat2 &covar);

  /** Create the factor of point `p_W` seen at pixel `z` from pose `T_WB` */
  static std::shared_ptr<VisionFactor>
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
