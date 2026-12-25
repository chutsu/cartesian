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
 * target to the plane of the target, the plane z = 0 of the target frame:
 *
 *   T_C0Tj = T_C0T0 * T_T0Tj
 *   p_Tj   = inv(T_C0Tj) * T_C0L * p_L
 *   e      = p_Tj.z / sigma
 *
 * where `T_C0T0` is the pose of target 0 relative to camera 0 at the time of
 * the scan, `T_T0Tj` the target extrinsic and `T_C0L` the LiDAR extrinsic.
 * The residual is 1D, the distance [m] weighted by the standard deviation
 * `sigma` of the LiDAR range noise.
 *
 * Parameters, in order: T_C0T0, T_T0Tj, T_C0L.
 *
 *     // A point of the scan on target j, T_C0T0 is the pose of the view
 *     double *T = T_C0T0.data();
 *     auto factor = LidarPlaneFactor::create(T, target, lidar, p_L, 0.01);
 *     add_factor(problem, factor, &huber_loss);
 */
struct LidarPlaneFactor : Factor {
  using Ptr = std::shared_ptr<LidarPlaneFactor>;

  Vec3 p_L;                      ///< LiDAR point on the target [m]
  double sigma;                  ///< Standard deviation of the distance [m]
  mutable double distance = 0.0; ///< Distance of the last evaluation [m]

  /** Constructor */
  LidarPlaneFactor(const std::vector<double *> &param_ptrs,
                   const std::vector<ParamBlock::Type> &param_types,
                   const Vec3 &p_L,
                   const double sigma);

  /** Create the factor of the point `p_L` of a scan on `target` */
  static LidarPlaneFactor::Ptr create(double *T_C0T0,
                                      const CalibTargetGeometry::Ptr &target,
                                      const LidarGeometry::Ptr &lidar,
                                      const Vec3 &p_L,
                                      const double sigma = 0.01);

  /** Evaluate the residual and its Jacobians w.r.t. the minimal parameters */
  bool eval(double const *const *params,
            double *res,
            double **jacs = nullptr) const override;
};

} // namespace cartesian
