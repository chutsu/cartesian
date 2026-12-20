#pragma once
#include <deque>
#include <vector>
#include <unordered_map>

#include "CalibProblem.hpp"
#include "../core/Core.hpp"
#include "../core/TransformChain.hpp"

namespace cartesian {

/** Calibration Target Query Tool */
struct CalibTargetChain : TransformChain {
  CalibTargetChain() = default;
  CalibTargetChain(const std::map<int, CameraGeometryPtr> &camera_geometries,
                   const std::map<int, CalibTargetData> &camera_measurements);
  virtual ~CalibTargetChain() = default;
};

} // namespace cartesian
