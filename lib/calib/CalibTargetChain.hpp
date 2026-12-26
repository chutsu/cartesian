#pragma once
#include <deque>
#include <unordered_map>
#include <vector>

#include "../core/TransformChain.hpp"

#include "CalibProblem.hpp"

namespace cartesian {

/**
 * Calibration Target Chain
 *
 * The transforms `T_TiTj` between calibration targets, found from the cameras
 * that see two or more targets at the same time. `find(i, j, T_TiTj)` returns
 * the transform between any two targets that are linked, directly or through
 * other targets, e.g. target 0 and target 2 through target 1 if no camera saw
 * both.
 *
 *     const CalibTargetChain chain{cameras, camera_data};
 *     Mat4 T_T0T1;
 *     if (chain.find(0, 1, T_T0T1) == 0) {
 *       targets.at(1)->set_extrinsic(T_T0T1);
 *     }
 */
struct CalibTargetChain : TransformChain {
  /**
   * Form the chain from the detected targets. For every timestamp and camera
   * that detected two or more targets (more than 5 corners), the pose of each
   * target in the camera is estimated with PnP, and the transform between the
   * first target and each of the others is inserted.
   *
   * `camera_geoms` are the cameras (camera id -> geometry) and `camera_data`
   * the detected targets (camera id -> timestamp -> target id -> target).
   */
  CalibTargetChain() = default;
  CalibTargetChain(const std::map<int, CameraGeometry::Ptr> &camera_geoms,
                   const std::map<int, CalibTarget::Data> &camera_data);
};

} // namespace cartesian
