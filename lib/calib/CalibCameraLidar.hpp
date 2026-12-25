#pragma once

#include <map>
#include <vector>

#include <ceres/ceres.h>

#include "../core/DataType.hpp"
#include "../factors/LidarPlaneFactor.hpp"
#include "../lidar/LidarScan.hpp"

#include "CalibCamera.hpp"

namespace cartesian {

/**
 * Camera-LiDAR calibrator, the extrinsic T_C0L of each LiDAR, the pose of the
 * LiDAR in the frame of camera 0, from views of planar calibration targets
 * held still in front of the cameras and the LiDARs. The cameras and the
 * targets are calibrated, their intrinsics and extrinsics are fixed.
 *
 * Each view is a camera image and the LiDAR scan nearest to it, within
 * `max_time_diff`. The pose of the targets in the view is from the camera,
 * the target is found in the scan around the pose, and its plane gives the
 * initial guess of T_C0L, from the views that agree, with RANSAC. The guess
 * is refined with the distance of every point of the target to its plane,
 * jointly with the poses of the views and the camera measurements.
 *
 * The config is the one of the camera calibration, with the calibrated
 * cameras, and a `lidar<i>` per LiDAR, its scans in
 * `<data_path>/lidar<i>/data/<timestamp>.pcd`, and its extrinsic, a guess
 * within about `init_margin`, identity by default:
 *
 *     lidar0:
 *       extrinsic: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
 *
 *     CalibCameraLidar calib;
 *     RETURN_IF_ERROR(calib.load("config.yaml"));
 *     RETURN_IF_ERROR(calib.solve());
 *     const Mat4 T_C0L = tf(calib.get_lidar_geometry(0)->extrinsic);
 *
 *     // Or with the measurements
 *     calib.add_lidar(0, tf_vec(T_C0L_guess));
 *     calib.add_lidar_measurement(0, scan);
 */
struct CalibCameraLidar : CalibCamera {
  using Ptr = std::shared_ptr<CalibCameraLidar>;

  /** Points of the targets in a scan, by timestamp and target id */
  using TargetPoints = std::map<timestamp_t, std::map<int, std::vector<Vec3>>>;

  // Settings
  double max_time_diff = 0.05;   ///< Max time from a scan to its image [s]
  double init_margin = 0.5;      ///< Margin of the targets of the guess [m]
  double target_margin = 0.1;    ///< Margin of the targets of the refine [m]
  double plane_threshold = 0.03; ///< Max distance to the plane [m]
  double lidar_sigma = 0.01;     ///< LiDAR range noise [m]
  int max_iters = 30;            ///< Max iterations of the solver
  bool init_extrinsic = true;    ///< Initial guess from the planes

  // Residuals
  ceres::HuberLoss huber_loss{1.0};
  std::map<int, std::vector<LidarPlaneFactor::Ptr>> lidar_factors;

  //////////////////////////////////////////////////////////////////////////////
  // VIEW METHODS                                                             //
  //////////////////////////////////////////////////////////////////////////////

  /** The scan of `lidar_id` nearest to `ts`, null if none within the time */
  LidarScan::Ptr find_scan(const int lidar_id, const timestamp_t ts) const;

  /** Points of the targets in the scans of `lidar_id` within `margin` */
  TargetPoints find_target_points(const int lidar_id, const double margin);

  //////////////////////////////////////////////////////////////////////////////
  // SOLVE                                                                    //
  //////////////////////////////////////////////////////////////////////////////

  /** Initial guess of the extrinsic of `lidar_id` from the target planes */
  Status initialize_lidar_extrinsic(const int lidar_id);

  /** Add the plane factors of the targets in the scans of `lidar_id` */
  Status add_lidar_factors(const int lidar_id);

  /** Calibrate the LiDARs */
  Status solve();
};

} // namespace cartesian
