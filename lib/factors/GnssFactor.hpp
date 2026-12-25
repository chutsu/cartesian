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
 * arm) and the baseline points along `b_B` in the body frame (the body x axis
 * by default). The heading is the angle of the baseline in the world xy
 * plane, counter-clockwise from the world x axis. The factor constrains the
 * pose `T_WB`:
 *
 *   d = C_WB * b_B
 *   e = sqrt_info * [r_WB + C_WB * r_BA - z_W; atan2(d_y, d_x) - z_h]
 *
 * with the heading error wrapped to [-pi, pi]. Without a heading the residual
 * is 3D, in meters, and with one it is 4D, in meters and radians. `covar` is
 * the covariance of the measurement, the position in the world frame then the
 * heading. The heading is not defined for a vertical baseline, `eval` returns
 * false then.
 */
struct GnssFactor : Factor {
  using Ptr = std::shared_ptr<GnssFactor>;

  Vec3 z_W;                  // Measured antenna position in world frame [m]
  std::optional<double> z_h; // Measured heading in the world frame [rad]
  Vec3 r_BA;                 // Antenna position in body frame (lever arm) [m]
  Vec3 b_B;                  // Baseline direction in the body frame
  MatX covar;                // Measurement covariance, position then heading
  MatX info;                 // Information matrix (inverse of covariance)
  MatX sqrt_info;            // Square root of the information matrix

  /** Constructor */
  GnssFactor(const std::vector<double *> &param_ptrs,
             const std::vector<ParamBlock::Type> &param_types,
             const Vec3 &z_W,
             const std::optional<double> &z_h,
             const Vec3 &r_BA,
             const Vec3 &b_B,
             const MatX &covar);

  /** Create the position factor of the body pose `T_WB` */
  static GnssFactor::Ptr create(double *T_WB,
                                const Vec3 &z_W,
                                const Vec3 &r_BA = Vec3::Zero(),
                                const Mat3 &covar = Mat3::Identity());

  /** Create the position and heading factor of the body pose `T_WB` */
  static GnssFactor::Ptr create(double *T_WB,
                                const Vec3 &z_W,
                                const double z_h,
                                const Vec3 &r_BA = Vec3::Zero(),
                                const Vec3 &b_B = Vec3{1.0, 0.0, 0.0},
                                const Mat4 &covar = Mat4::Identity());

  /** Get covariance matrix */
  MatX get_covariance_matrix() const;

  /** Evaluate the residual and its Jacobians w.r.t. the minimal parameters */
  bool eval(double const *const *params,
            double *res,
            double **jacs = nullptr) const override;
};

} // namespace cartesian
