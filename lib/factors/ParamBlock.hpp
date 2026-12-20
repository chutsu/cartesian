#pragma once
#include "../core/Core.hpp"

namespace cartesian {

/** Parameter Block **/
struct ParamBlock {
  enum Type {
    POSE,
    EXTRINSIC,
    POINT,
    VELOCITY,
    BIAS,
    TIME_DELAY,
    INTRINSIC8,
    INTRINSIC9,
    IMU_BIASES, // Accel and gyro bias
    FIDUCIAL,
  };

  /** Get Parameter Size */
  static int get_param_size(const ParamBlock::Type type);

  /** Get Local Size */
  static int get_local_size(const ParamBlock::Type type);

  /**
   * Update the parameter `x` of `type` by `delta` in its tangent space, the
   * result is `x_plus`, which may be `x`. The poses are updated with
   * `r + dr` and `q * exp(dalpha)`, delta = [dr, dalpha]. Every other type is
   * a vector space, `x + delta`.
   */
  static void plus(const ParamBlock::Type type,
                   const double *x,
                   const double *delta,
                   double *x_plus);

  /**
   * Difference `y - x` of two parameters of `type` in the tangent space, the
   * inverse of `plus`: plus(x, minus(y, x)) = y and minus(plus(x, d), x) = d.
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
