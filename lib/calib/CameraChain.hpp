#pragma once
#include <deque>
#include <vector>
#include <unordered_map>

#include "CalibProblem.hpp"
#include "../core/Core.hpp"
#include "../core/TransformChain.hpp"

namespace cartesian {

/** Camera Chain Query Tool */
struct CameraChain : TransformChain {
  CameraChain() = default;
  CameraChain(const std::map<int, CameraGeometryPtr> &camera_geometries,
              const std::map<int, CalibTargetData> &camera_measurements);
  virtual ~CameraChain() = default;
};

} // namespace cartesian
