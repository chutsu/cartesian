#pragma once

#include <utility>

#include "../ceres/PoseManifold.hpp"
#include "../core/DataType.hpp"
#include "../factors/CalibCameraImuFactor.hpp"
#include "../factors/ImuFactor.hpp"

#include "CalibProblem.hpp"

namespace cartesian {

/**
 * Camera-IMU calibrator: estimates the extrinsics of the cameras and the IMU,
 * and optionally the time delay of the cameras and the readout time of a
 * rolling shutter, from the views of a calibration target and the IMU
 * measurements, added in time order.
 *
 *     CalibCameraImu calib;
 *     calib.add_target(target_config, tf_vec());
 *     RETURN_IF_ERROR(calib.add_camera(0, "BrownConrady4", res, params, ext));
 *     calib.add_imu(0, imu_params, tf_vec());
 *     for (const timestamp_t ts : timeline.timestamps) { // In time order
 *       ... // calib.add_measurement(ts, acc, gyr) or (ts, camera_id, target)
 *     }
 *     calib.solve();
 */
struct CalibCameraImu : CalibProblem {
  using CameraResiduals = std::map<int, Factor::Ptrs>;
  using ImuResiduals = std::map<int, ImuFactor::Ptr>;
  using CameraBuffers = std::map<int, CalibTarget::Map>;

  // Settings
  bool verbose = true;
  bool estimate_time_delay = true;
  bool estimate_readout_time = false; // Needs `estimate_time_delay`
  int max_iters = 100;
  int num_iters = 0;
  double final_cost = 0.0;

  // Rolling shutter readout time [s], the pixel on row `v` of an image with
  // `height` rows is captured `readout_time * v / height` after the first row.
  // It is the initial estimate if `estimate_readout_time`, otherwise it is the
  // known readout time and held constant, 0 for a global shutter
  double readout_time = 0.0;
  bool readout_time_added = false;

  // Residuals
  std::map<timestamp_t, CameraResiduals> camera_resblocks;
  std::map<timestamp_t, ImuResiduals> imu_resblocks;

  // State
  bool imu_started = false;
  bool camera_started = false;
  timestamp_t camera_ts = 0; // Time of the latest camera measurement
  bool initialized = false;

  // Buffers
  ImuBuffer imu_buffer;
  CameraBuffers camera_buffers;
  CameraBuffers prev_camera_buffers;

  /** Constructors */
  CalibCameraImu() = default;

  /**
   * Load the calibration config `config_file`, see `CalibProblem::load`, and
   * the rolling shutter settings
   */
  Status load(const std::string &config_file) override;

  /** True if the rolling shutter readout time is estimated or known (not 0) */
  bool use_readout_time() const;

  /** Add the rolling shutter readout time parameter to the problem */
  void add_readout_time();

  /** Print the rolling shutter readout time */
  void print_readout_time(FILE *fp) const;

  /** Find target with the most observations */
  std::pair<int, int> find_optimal_target();

  /** Estimate sensor pose T_WS */
  int estimate_sensor_pose(Mat4 &T_WS);

  /** Estimate camera pose T_C0T0 */
  int estimate_camera_pose(Mat4 &T_C0T0);

  /** Add camera calibration view */
  virtual void add_view(const timestamp_t ts, const Mat4 &T_WS);

  /**
   * Make the camera error of the target point `point_id`, measured at `z_km1`
   * in the view at `ts_km1` and at `z_k` in the view at `ts_k`
   */
  virtual Factor::Ptr
  create_camera_error(const timestamp_t ts_km1,
                      const timestamp_t ts_k,
                      const CameraGeometry::Ptr &camera,
                      const ImuGeometry::Ptr &imu,
                      const CalibTargetGeometry::Ptr &target,
                      double *pose_km1,
                      double *pose_k,
                      double *target_pose,
                      double *time_delay,
                      const int point_id,
                      const Vec2 &z_km1,
                      const Vec2 &z_k);

  /** Add the imu error between the views at `ts_km1` and `ts_k` */
  virtual void add_imu_error(const timestamp_t ts_km1, const timestamp_t ts_k);

  /** Initialize */
  void initialize(const timestamp_t ts);

  /** Add IMU measurement */
  void add_measurement(const timestamp_t ts,
                       const Vec3 &imu_acc,
                       const Vec3 &imu_gyr);

  /** Add camera measurement */
  void add_measurement(const timestamp_t ts,
                       const int camera_id,
                       const CalibTarget::Ptr &calib_target);

  /** Solve */
  void solve();
};

} // namespace cartesian
