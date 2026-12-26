#pragma once
#include <deque>
#include <unordered_map>
#include <vector>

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
 *
 *     const CameraChain chain{cameras, camera_data};
 *     Mat4 T_C0C1;
 *     if (chain.find(0, 1, T_C0C1) == 0) {
 *       cameras.at(1)->set_extrinsic(T_C0C1);
 *     }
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
  CameraChain(const std::map<int, CameraGeometry::Ptr> &camera_geoms,
              const std::map<int, CalibTarget::Data> &camera_data);
};

} // namespace cartesian
