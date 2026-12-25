#pragma once
#include "../calib/CalibTargetGeometry.hpp"
#include "../camera/CameraGeometry.hpp"
#include "../core/DataType.hpp"
#include "../core/LinearAlgebra.hpp"
#include "../imu/ImuGeometry.hpp"

#include "Factor.hpp"

namespace cartesian {

/**
 * Reprojection error of a calibration target point in a camera-imu
 * calibration, optionally with the time delay between the camera and imu.
 *
 * The point `p_Tj` of the target, seen by camera `i` at the pixel `z_k`, is
 * transformed to the camera frame and projected with the camera model `h`:
 *
 *   T_CiTj = inv(T_C0Ci) * T_C0S * inv(T_WS) * T_WT0 * T_T0Tj
 *   p_Ci   = T_CiTj * p_Tj
 *   e      = sqrt_info * (z_k - h(intrinsic, p_Ci))
 *
 * where `T_WS` is the imu (sensor) pose, `T_WT0` the target pose, `T_T0Tj` the
 * extrinsic of the target point's tag w.r.t. the target, `T_C0S` the imu
 * extrinsic and `T_C0Ci` the camera extrinsic, both w.r.t. camera 0. The
 * residual is 2D, in pixels, weighted by the square root information of the
 * pixel covariance. The residual and the Jacobians are zero if `p_Ci` does not
 * project into the image (see `valid`).
 *
 * The mode selects the sensor pose `T_WS`:
 *
 * - STANDARD:    T_WS = T_WS_k, the pose at the time of the image
 * - POSE_INTERP: T_WS is the pose at k extrapolated by the time delay `td`,
 *                with the motion between k-1 and k (constant velocity)
 *
 *     alpha = td / (t_k - t_km1)
 *     r_WS  = r_k + alpha * (r_k - r_km1)
 *     C_WS  = C_k * Exp(alpha * Log(C_km1' * C_k))
 *
 * With a rolling shutter the rows are captured one after the other, the image
 * timestamp is the capture time of the first row and a pixel on the row `v` of
 * an image with `height` rows is captured `readout * v / height` later. For
 * POSE_INTERP with a readout time the delay of the pixel `z_k` is
 *
 *   delay = td + readout * z_k.y / height
 *
 * in place of `td` above. The row is the measured row of `z_k`, so the delay
 * does not depend on the estimated state.
 *
 * Parameters, in order: T_WS_k, T_WT0, p_Tj, T_T0Tj, T_C0S, T_C0Ci, intrinsic,
 * and for POSE_INTERP also td, T_WS_km1 and, for a rolling shutter, readout.
 *
 *     // A corner of the target seen at the pixel z_k by the camera at ts_k,
 *     // between the sensor poses at ts_km1 and ts_k
 *     const auto mode = CalibCameraImuFactor::POSE_INTERP;
 *     auto factor = CalibCameraImuFactor::create(mode,
 *                                                ts_km1,
 *                                                ts_k,
 *                                                camera,
 *                                                imu,
 *                                                target,
 *                                                pose_km1,
 *                                                pose_k,
 *                                                target_pose,
 *                                                &time_delay,
 *                                                point_id,
 *                                                z_k);
 */
struct CalibCameraImuFactor : Factor {
  using Ptr = std::shared_ptr<CalibCameraImuFactor>;

  /** Factor mode, selects how the reprojection error is computed */
  enum Mode {
    STANDARD,   // Standard
    POSE_INTERP // Interpolated pose
  };

  // Config
  Mode mode = STANDARD;                // Factor mode
  CameraGeometry::Ptr camera_geometry; // Camera geometry

  // Measurement
  timestamp_t ts_km1; // Previous timestamp
  timestamp_t ts_k;   // Current timestamp
  Vec2 z_k;           // Measured pixel

  // Noise model
  Mat2 covar;     // Covariance
  Mat2 info;      // Information
  Mat2 sqrt_info; // Sqrt information

  // Evaluation
  mutable bool valid = true; // Last eval validity
  mutable Vec2 residuals;    // Last residuals

  /** Zero the Jacobians that are asked for, the point is not valid */
  void zero_jacobians(double **jacs) const;

  /** Constructor, `z_k` is the measured pixel and `covar` its covariance */
  CalibCameraImuFactor(const Mode mode,
                       const timestamp_t ts_km1,
                       const timestamp_t ts_k,
                       const CameraGeometry::Ptr &camera_geometry,
                       const std::vector<double *> &param_ptrs,
                       const std::vector<ParamBlock::Type> &param_types,
                       const Vec2 &z_k,
                       const Mat2 &covar);

  /**
   * Create the factor of target point `point_id`, measured at `z_k`. With a
   * `readout_time` [s] the rolling shutter of the camera is estimated, only for
   * POSE_INTERP, see the class description. It is null for a global shutter.
   */
  static CalibCameraImuFactor::Ptr
  create(CalibCameraImuFactor::Mode mode,
         const timestamp_t ts_km1,
         const timestamp_t ts_k,
         const CameraGeometry::Ptr &camera,
         const ImuGeometry::Ptr &imu,
         const CalibTargetGeometry::Ptr &target,
         double *sensor_pose_km1,
         double *sensor_pose_k,
         double *target_pose,
         double *time_delay,
         const int point_id,
         const Vec2 &z_k,
         const Mat2 &covar = eye(2),
         double *readout_time = nullptr);

  /** Get the covariance of the pixel measurement */
  Mat2 get_covariance_matrix() const;

  /** Get the last reprojection error [px], false if the point is not valid */
  bool get_residuals(Vec2 &r) const;

  /** Get the norm of the reprojection error [px] of the last evaluation */
  bool get_reproj_error(double *error) const;

  /** Evaluate the residual with the pose at the time of the view */
  bool eval_std(double const *const *params, double *res, double **jacs) const;

  /** Evaluate the residual with the pose extrapolated by the time delay */
  bool eval_pi(double const *const *params, double *res, double **jacs) const;

  /** Evaluate the residual of the mode, with minimal Jacobians */
  bool eval(double const *const *params,
            double *res,
            double **jacs) const override;
};

} // namespace cartesian
