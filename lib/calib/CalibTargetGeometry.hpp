#pragma once
#include <map>
#include <memory>

#include "../core/DataType.hpp"

namespace cartesian {

/** Calibration Target Geometry */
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
