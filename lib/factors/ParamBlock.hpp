#pragma once

namespace cartesian {

/**
 * Parameter blocks: the types of the parameters of the factors, their sizes,
 * the sizes of their tangent spaces, and the update and difference of a
 * parameter in its tangent space. The poses are x y z qx qy qz qw, with a 6D
 * tangent space, the other types are vector spaces.
 *
 *     ParamBlock::get_param_size(ParamBlock::POSE); // 7
 *     ParamBlock::get_local_size(ParamBlock::POSE); // 6
 *     ParamBlock::intrinsic_type(camera->intrinsic.size()); // e.g. INTRINSIC8
 *
 *     // x_plus = x [+] delta, and back
 *     ParamBlock::plus(ParamBlock::POSE, x, delta, x_plus);
 *     ParamBlock::minus(ParamBlock::POSE, x_plus, x, delta);
 */
struct ParamBlock {
  enum Type {
    // Poses [r, q], quaternion q = [x, y, z, w], size 7
    POSE,      ///< Pose, tangent space [dr, dalpha] (6)
    POSE_TILT, ///< Pose, tangent space only the world roll and pitch (2)
    EXTRINSIC, ///< Sensor extrinsics pose, tangent space as `POSE` (6)
    FIDUCIAL,  ///< Calibration target pose, tangent space as `POSE` (6)

    // Vectors, tangent space is the vector space `x + delta`
    POINT,     ///< 3D point (3)
    VELOCITY,  ///< 3D velocity (3)
    BIAS_ACC,  ///< Accelerometer bias (3)
    BIAS_GYR,  ///< Gyroscope bias (3)
    LEVER_ARM, ///< Sensor position in the body frame, e.g. gnss antenna (3)
    BASELINE,  ///< Direction between two sensors in the body frame (3)

    // Scalars
    TIME_DELAY, ///< Time delay of the camera w.r.t. the imu (1)
    SCALE,      ///< Scale, e.g. of the ranges of a LiDAR (1)

    // Camera intrinsics
    INTRINSIC4,  ///< Camera intrinsics (4)
    INTRINSIC5,  ///< Camera intrinsics (5)
    INTRINSIC6,  ///< Camera intrinsics (6)
    INTRINSIC8,  ///< Camera intrinsics (8)
    INTRINSIC9,  ///< Camera intrinsics (9)
    INTRINSIC10, ///< Camera intrinsics (10)
  };

  /** Get Parameter Size */
  static int get_param_size(const ParamBlock::Type type);

  /** Get Local Size */
  static int get_local_size(const ParamBlock::Type type);

  /** Camera intrinsics type of `size` parameters, e.g. `INTRINSIC8` for 8 */
  static ParamBlock::Type intrinsic_type(const int size);

  /**
   * Update the parameter `x` of `type` by `delta` in its tangent space, the
   * result is `x_plus`, which may be `x`. The poses are updated with
   * `r + dr` and `q * exp(dalpha)`, delta = [dr, dalpha]. Every other type is
   * a vector space, `x + delta`. `POSE_TILT` is a pose that is only updated by
   * its roll and pitch in the world frame, `delta` = [d0, d1],
   * r' = r and q' = Exp([d0, d1, 0]) * q.
   */
  static void plus(const ParamBlock::Type type,
                   const double *x,
                   const double *delta,
                   double *x_plus);

  /**
   * Difference `y - x` of two parameters of `type` in the tangent space, the
   * inverse of `plus`: plus(x, minus(y, x)) = y and minus(plus(x, d), x) = d.
   * For `POSE_TILT` the translation and yaw difference of `y` and `x` are
   * ignored.
   */
  static void minus(const ParamBlock::Type type,
                    const double *y,
                    const double *x,
                    double *y_minus_x);

  /** Perturb parameter based on type */
  static void perturb(const ParamBlock::Type type,
                      const int i,
                      const double step,
                      double *ptr);
};

} // namespace cartesian
