#pragma once
#include <map>
#include <memory>

#include "../core/DataType.hpp"

namespace cartesian {

/**
 * Geometry of a calibration target in a calibration problem: its id, its points
 * in the target frame, and its extrinsic, the pose of the target relative to
 * target 0.
 *
 *     const auto points = config.get_object_points();
 *     auto target = std::make_shared<CalibTargetGeometry>(0, tf_vec(), points);
 *     target->set_extrinsic(T_T0Tj);
 */
struct CalibTargetGeometry {
  using Ptr = std::shared_ptr<CalibTargetGeometry>;

  int target_id;
  Vec7 extrinsic;
  std::map<int, Vec3> points;

  /** Constructors */
  CalibTargetGeometry(const int target_id_,
                      const Vec7 &extrinsic_,
                      const std::map<int, Vec3> &target_points_);

  /** Set extrinsic */
  void set_extrinsic(const Mat4 &extrinsic);
};

} // namespace cartesian
