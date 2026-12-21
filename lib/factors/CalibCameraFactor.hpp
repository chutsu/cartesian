#pragma once
#include "../calib/CalibTargetGeometry.hpp"
#include "../camera/CameraGeometry.hpp"
#include "../core/DataType.hpp"
#include "../core/LinearAlgebra.hpp"

#include "Factor.hpp"

namespace cartesian {

/**
 * Reprojection factor of a calibration target point in a camera calibration.
 *
 * Projects the target point `p_Tj` into camera `Ci` through the pose of the
 * target relative to camera 0 and the camera extrinsic, and compares it to the
 * measured pixel `z`, with the camera model `h`:
 *
 *   T_CiTj = inv(T_C0Ci) * T_C0T0 * T_T0Tj
 *   p_Ci   = T_CiTj * p_Tj
 *   e      = sqrt_info * (z - h(intrinsic, p_Ci))
 *
 * where `T_C0T0` is the pose of the target relative to camera 0, `T_T0Tj` the
 * extrinsic of the target point's tag w.r.t. the target and `T_C0Ci` the
 * extrinsic of camera `i` w.r.t. camera 0. The residual is 2D, in pixels,
 * weighted by the square root information of the pixel covariance. `valid()`
 * is false if `p_Ci` does not project into the image, and the residual and
 * Jacobians are zero then.
 *
 * Parameters, in order: T_C0T0, p_Tj, T_T0Tj, T_C0Ci, intrinsic.
 */
class CalibCameraFactor : public Factor {
public:
  using Ptr = std::shared_ptr<CalibCameraFactor>;

private:
  // Geometry
  CameraGeometry::Ptr camera_geometry_;
  CalibTargetGeometry::Ptr target_geometry_;

  // Measurement
  Vec2 z_;

  // Noise model
  Mat2 covar_;
  Mat2 info_;
  Mat2 sqrt_info_;

  // Evaluation state
  mutable bool valid_ = true;
  mutable Vec2 residuals_;

public:
  /** Constructor */
  CalibCameraFactor(const CameraGeometry::Ptr &camera_geometry,
                    const std::vector<double *> &param_ptrs,
                    const std::vector<ParamBlock::Type> &param_types,
                    const Vec2 &z,
                    const Mat2 &covar = eye(2));

  /** Create the factor of target point `point_id`, measured at pixel `z` */
  static CalibCameraFactor::Ptr create(const CameraGeometry::Ptr &camera,
                                       const CalibTargetGeometry::Ptr &target,
                                       const int point_id,
                                       double *T_C0T0,
                                       const Vec2 &z,
                                       const Mat2 &covar = eye(2));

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
