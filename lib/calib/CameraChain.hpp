#pragma once
#include <deque>
#include <unordered_map>
#include <vector>

#include "../core/Core.hpp"
#include "../core/TransformChain.hpp"

#include "CalibProblem.hpp"

namespace cartesian {

/**
 * Camera Chain
 *
 * The transforms `T_CiCj` between cameras (the camera extrinsics), found from
 * the calibration targets that two or more cameras see at the same time.
 * `find(i, j, T_CiCj)` returns the transform between any two cameras that are
 * linked, directly or through other cameras, e.g. cam0 and cam2 through cam1
 * if no target was seen by both.
 */
struct CameraChain : TransformChain {
  /**
   * Form the chain from the detected targets. For every timestamp and target
   * that two or more cameras detected (more than 5 corners), the pose of the
   * target in each camera is estimated with PnP, and the transform between the
   * first camera and each of the others is inserted.
   *
   * `camera_geoms` are the cameras (camera id -> geometry) and `camera_data`
   * the detected targets (camera id -> timestamp -> target id -> target).
   */
  CameraChain() = default;
  CameraChain(const std::map<int, CameraGeometryPtr> &camera_geoms,
              const std::map<int, CalibTargetData> &camera_data);
  virtual ~CameraChain() = default;
};

} // namespace cartesian
