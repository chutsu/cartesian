#pragma once
#include <optional>

#include "../core/DataType.hpp"

#include "Factor.hpp"

namespace cartesian {

/**
 * Gnss factor
 *
 * A measurement `z_W` of the position of the gnss antenna in the world frame
 * and, optionally, a measurement `z_h` of the heading of the baseline between
 * two gnss antennas. The antenna sits at `r_BA` in the body frame (the lever
 * arm) and the baseline points along `b_B` in the body frame. The heading is
 * the angle of the baseline in the world xy plane, counter-clockwise from the
 * world x axis. The factor constrains the pose `T_WB`, the lever arm `r_BA`, a
 * `ParamBlock::LEVER_ARM`, and with a heading the baseline `b_B`, a
 * `ParamBlock::BASELINE`. Set them constant in the problem to keep them fixed.
 * The heading does not depend on the length of `b_B`, so its length is not
 * observable:
 *
 *   d = C_WB * b_B
 *   e = sqrt_info * [r_WB + C_WB * r_BA - z_W; atan2(d_y, d_x) - z_h]
 *
 * with the heading error wrapped to [-pi, pi]. Without a heading the residual
 * is 3D, in meters, and with one it is 4D, in meters and radians. `covar` is
 * the covariance of the measurement, the position in the world frame then the
 * heading. The heading is not defined for a vertical baseline, `eval` returns
 * false then.
 *
 *     // The antenna position z_W, r_BA is the antenna in the body frame
 *     auto position = GnssFactor::create(T_WB, r_BA, z_W, covar3);
 *
 *     // With the heading z_h of the baseline b_B between two antennas
 *     auto heading = GnssFactor::create(T_WB, r_BA, b_B, z_W, z_h, covar4);
 */
struct GnssFactor : Factor {
  using Ptr = std::shared_ptr<GnssFactor>;

  // Measurement
  Vec3 z_W;                  // Measured antenna position in the world frame [m]
  std::optional<double> z_h; // Measured heading in the world frame [rad]

  // Noise model
  MatX covar;     // Measurement covariance, position then heading
  MatX info;      // Information matrix (inverse of covariance)
  MatX sqrt_info; // Square root of the information matrix (weights residual)

  /** Constructor */
  GnssFactor(const std::vector<double *> &param_ptrs,
             const std::vector<ParamBlock::Type> &param_types,
             const Vec3 &z_W,
             const std::optional<double> &z_h,
             const MatX &covar);

  /** Create the position factor of the pose `T_WB` and lever arm `r_BA` */
  static GnssFactor::Ptr create(double *T_WB,
                                double *r_BA,
                                const Vec3 &z_W,
                                const Mat3 &covar = Mat3::Identity());

  /** Create the position and heading factor of `T_WB`, `r_BA` and `b_B` */
  static GnssFactor::Ptr create(double *T_WB,
                                double *r_BA,
                                double *b_B,
                                const Vec3 &z_W,
                                const double z_h,
                                const Mat4 &covar = Mat4::Identity());

  /** Get covariance matrix */
  MatX get_covariance_matrix() const;

  /** Evaluate the residual and its Jacobians w.r.t. the minimal parameters */
  bool eval(double const *const *params,
            double *res,
            double **jacs = nullptr) const override;
};

} // namespace cartesian
