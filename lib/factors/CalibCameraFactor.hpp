#pragma once
#include "Factor.hpp"
#include "../camera/CameraGeometry.hpp"
#include "../calib/CalibTargetGeometry.hpp"

namespace cartesian {

// Forward declaration
class CalibCameraFactor;
using CalibCameraFactorPtr = std::shared_ptr<CalibCameraFactor>;

/**
 * Reprojection factor of a calibration target point in a camera calibration.
 *
 * Projects the target point into camera `Ci` through the pose of the target
 * and the camera extrinsic, and compares it to the measured pixel `z`. The
 * residual is 2D, in pixels, weighted by the square root information.
 */
class CalibCameraFactor : public Factor {
private:
  // Geometry
  std::shared_ptr<CameraGeometry> camera_geometry_;
  std::shared_ptr<CalibTargetGeometry> target_geometry_;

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
  CalibCameraFactor(const std::shared_ptr<CameraGeometry> &camera_geometry,
                    const std::vector<double *> &param_ptrs,
                    const std::vector<ParamBlock::Type> &param_types,
                    const Vec2 &z,
                    const Mat2 &covar = eye(2));

  /** Create the factor of target point `point_id`, measured at pixel `z` */
  static std::shared_ptr<CalibCameraFactor>
  create(const std::shared_ptr<CameraGeometry> &camera,
         const std::shared_ptr<CalibTargetGeometry> &target,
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
