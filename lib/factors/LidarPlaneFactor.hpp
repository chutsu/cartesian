#pragma once

#include <memory>

#include "../calib/CalibTargetGeometry.hpp"
#include "../core/DataType.hpp"
#include "../lidar/LidarGeometry.hpp"

#include "Factor.hpp"
#include "ParamBlock.hpp"

namespace cartesian {

/**
 * LiDAR plane factor, the distance of a LiDAR point `p_L` on a calibration
 * target to a plane n * p = offset of the target frame, by default the plane
 * of the target, z = 0. A plane through an edge of the board, perpendicular
 * to the board, e.g. x = max_x, gives the distance of an edge point of the
 * board to its edge.
 *
 *   T_C0Tj = T_C0T0 * T_T0Tj
 *   p_Tj   = inv(T_C0Tj) * T_C0L * (s * p_L)
 *   e      = (n * p_Tj - offset) / (s * sigma)
 *
 * where `T_C0T0` is the pose of target 0 relative to camera 0 at the time of
 * the scan, `T_T0Tj` the target extrinsic, `T_C0L` the LiDAR extrinsic and
 * `s` the scale of the LiDAR ranges, see `LidarGeometry`. The residual is
 * 1D, the distance [m] in the units of the LiDAR, divided by `s`, weighted
 * by the standard deviation `sigma` of the LiDAR range noise. The noise of
 * the points scales with them, without the division a free scale would
 * shrink to shrink the noise.
 *
 * Parameters, in order: T_C0T0, T_T0Tj, T_C0L, s.
 *
 *     // A point of the scan on target j, T_C0T0 is the pose of the view
 *     double *T = T_C0T0.data();
 *     auto factor = LidarPlaneFactor::create(T, target, lidar, p_L, 0.01);
 *     add_factor(problem, factor, &huber_loss);
 *
 *     // An edge point of the board on its edge x = max_x
 *     const Vec3 n{1.0, 0.0, 0.0};
 *     auto edge = LidarPlaneFactor::create(T, target, lidar, p_L, 0.02, n, x);
 */
struct LidarPlaneFactor : Factor {
  using Ptr = std::shared_ptr<LidarPlaneFactor>;

  Vec3 p_L;                      ///< LiDAR point on the target [m]
  double sigma;                  ///< Standard deviation of the distance [m]
  Vec3 normal;                   ///< Normal n of the plane, target frame
  double offset;                 ///< Offset of the plane n * p = offset [m]
  mutable double distance = 0.0; ///< Distance of the last evaluation [m]

  /** Constructor */
  LidarPlaneFactor(const std::vector<double *> &param_ptrs,
                   const std::vector<ParamBlock::Type> &param_types,
                   const Vec3 &p_L,
                   const double sigma,
                   const Vec3 &normal = Vec3::UnitZ(),
                   const double offset = 0.0);

  /**
   * Create the factor of the point `p_L` of a scan on `target`, to the plane
   * n * p = `offset` of the target frame, of the unit `normal` n
   */
  static LidarPlaneFactor::Ptr create(double *T_C0T0,
                                      const CalibTargetGeometry::Ptr &target,
                                      const LidarGeometry::Ptr &lidar,
                                      const Vec3 &p_L,
                                      const double sigma = 0.01,
                                      const Vec3 &normal = Vec3::UnitZ(),
                                      const double offset = 0.0);

  /** Evaluate the residual and its Jacobians w.r.t. the minimal parameters */
  bool eval(double const *const *params,
            double *res,
            double **jacs = nullptr) const override;
};

} // namespace cartesian
