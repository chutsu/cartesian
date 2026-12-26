#pragma once
#include "../calib/aprilgrid/AprilGridConfig.hpp"
#include "../ceres/CeresBlock.hpp"
#include "../ceres/CeresFactor.hpp"
#include "../ceres/PoseManifold.hpp"
#include "../core/DataType.hpp"
#include "../core/SO3.hpp"
#include "../factors/CalibCameraFactor.hpp"
#include "../imu/ImuParams.hpp"
#include "../imu/ImuPreintegrate.hpp"
#include "../timeline/Timeline.hpp"

#include "CalibTargetChain.hpp"
#include "CameraChain.hpp"
#include "SolvePnp.hpp"

namespace cartesian {

/**
 * Initial estimates of a calibration: the camera intrinsics from the views of
 * the targets, the camera and target extrinsics, and the camera-IMU extrinsic.
 *
 *     auto &data = problem.get_all_camera_data();
 *     auto &cameras = problem.get_all_camera_geometries();
 *     CalibInit::initialize_camera_intrinsics(data, target_points, cameras);
 *     RETURN_IF_ERROR(
 *         CalibInit::initialize_camera_extrinsics(data, cameras, targets));
 */
struct CalibInit {
  /**
   * Initialize camera intrinsics, `target_points` are the points of every
   * calibration target (target id -> point id -> p_T)
   */
  static void initialize_camera_intrinsics(
      const std::map<int, CalibTarget::Data> camera_data,
      const std::map<int, std::map<int, Vec3>> target_points,
      std::map<int, CameraGeometry::Ptr> &cam_geoms,
      const bool verbose = false);

  /** Initialize camera intrinsics, with AprilGrid calibration targets */
  static void initialize_camera_intrinsics(
      const std::map<int, CalibTarget::Data> camera_data,
      const std::map<int, AprilGridConfig> target_configs,
      std::map<int, CameraGeometry::Ptr> &cam_geoms,
      const bool verbose = false);

  /**
   * Initialize camera-camera extrinsics, an error if a camera or a target has
   * no observations in common with the first
   */
  static Status initialize_camera_extrinsics(
      const std::map<int, CalibTarget::Data> camera_data,
      std::map<int, CameraGeometry::Ptr> &cam_geoms,
      std::map<int, CalibTargetGeometry::Ptr> &target_geoms,
      const bool verbose = false);

  /** Initialize camera-imu extrinsics */
  static Mat4 initialize_camera_imu_extrinsic(
      const Timeline &timeline,
      const std::map<int, CameraGeometry::Ptr> &cam_geoms,
      const ImuParams &imu_params);
};

} // namespace cartesian
