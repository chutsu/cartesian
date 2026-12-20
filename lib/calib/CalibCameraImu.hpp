#pragma once

#include "../ceres/PoseManifold.hpp"
#include "../factors/CalibCameraImuFactor.hpp"
#include "../factors/ImuFactor.hpp"

#include "CalibProblem.hpp"

namespace cartesian {

/** Camera-IMU Calibrator **/
struct CalibCameraImu : CalibProblem {
  // Settings
  bool verbose = true;
  bool estimate_time_delay = true;
  bool estimate_readout_time = false; // Needs `estimate_time_delay`
  int max_iters = 100;
  int num_iters = 0;
  double final_cost = 0.0;

  // Rolling shutter readout time [s], the pixel on row `v` of an image with
  // `height` rows is captured `readout_time_ * v / height` after the first row.
  // It is the initial estimate if `estimate_readout_time`, otherwise it is the
  // known readout time and held constant, 0 for a global shutter
  double readout_time_ = 0.0;
  bool readout_time_added_ = false;

  // Residuals
  using CameraResiduals = std::map<int, FactorPtrs>;
  using ImuResiduals = std::map<int, ImuFactorPtr>;
  using CameraBuffers = std::map<int, CalibTargetMap>;
  std::map<timestamp_t, CameraResiduals> camera_resblocks;
  std::map<timestamp_t, ImuResiduals> imu_resblocks;

  // State
  bool imu_started = false;
  bool camera_started = false;
  timestamp_t camera_ts_ = 0; // Time of the latest camera measurement
  bool initialized = false;

  // Buffers
  ImuBuffer imu_buffer;
  CameraBuffers camera_buffers;
  CameraBuffers prev_camera_buffers;

  /** Constructor / destructor **/
  CalibCameraImu() = default;
  CalibCameraImu(const std::string &config_file);
  virtual ~CalibCameraImu() = default;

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
  virtual FactorPtr create_camera_error(const timestamp_t ts_km1,
                                        const timestamp_t ts_k,
                                        const CameraGeometryPtr &camera,
                                        const ImuGeometryPtr &imu,
                                        const CalibTargetGeometryPtr &target,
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
                       const CalibTargetPtr &calib_target);

  /** Solve */
  void solve();
};

} // namespace cartesian
