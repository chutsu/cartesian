#pragma once
#include <filesystem>
#include <memory>
#include <set>

#include "../calib/CalibInit.hpp"
#include "../camera/CameraGeometry.hpp"
#include "../ceres/CeresBlock.hpp"
#include "../ceres/CeresFactor.hpp"
#include "../ceres/PoseManifold.hpp"
#include "../ceres/TiltManifold.hpp"
#include "../core/DataType.hpp"
#include "../factors/CalibCameraFactor.hpp"
#include "../imu/ImuBiases.hpp"
#include "../imu/ImuBuffer.hpp"
#include "../imu/ImuGeometry.hpp"
#include "../imu/ImuParams.hpp"
#include "../lidar/LidarGeometry.hpp"
#include "../lidar/LidarScan.hpp"

#include "aprilgrid/AprilGrid.hpp"
#include "aprilgrid/AprilGridConfig.hpp"
#include "aprilgrid/AprilGridDetector.hpp"
#include "charuco/Charuco.hpp"
#include "charuco/CharucoDetector.hpp"
#include "checkerboard/Checkerboard.hpp"
#include "checkerboard/CheckerboardDetector.hpp"
#include "CalibTarget.hpp"
#include "CalibTargetConfig.hpp"
#include "CalibTargetGeometry.hpp"
#include "SolvePnp.hpp"

namespace cartesian {

/**
 * Calibration problem: the targets, cameras, IMUs and LiDARs of a
 * calibration, their data, and the Ceres problem of their parameters. The
 * calibrators, `CalibCamera`, `CalibCameraImu` and `CalibCameraLidar`, build
 * on it.
 *
 *     CalibProblem problem;
 *     RETURN_IF_ERROR(problem.load("config.yaml")); // Detects the targets
 *     const CameraGeometry::Ptr &cam0 = problem.get_camera_geometry(0);
 *     const CalibTarget::Data &cam0_data = problem.get_camera_data(0);
 */
struct CalibProblem {
  using Ptr = std::shared_ptr<CalibProblem>;

  // Settings
  bool verbose = false;
  fs::path config_path;
  fs::path data_path;

  // Calibration Target
  std::map<int, CalibTargetConfig::Ptr> target_configs;

  // Data
  std::set<timestamp_t> timestamps;
  std::map<timestamp_t, Vec7> poses;
  std::map<timestamp_t, Vec3> velocities;
  std::map<timestamp_t, ImuBiases> imu_biases;
  Vec7 target_pose;
  double time_delay = 0.0;
  bool time_delay_added = false;

  std::map<int, CalibTarget::Data> camera_data;
  std::map<int, ImuBuffer> imu_data;
  std::map<int, std::map<timestamp_t, LidarScan::Ptr>> lidar_data;
  std::map<int, CalibTargetGeometry::Ptr> target_geometries;
  std::map<int, CameraGeometry::Ptr> camera_geometries;
  std::map<int, ImuGeometry::Ptr> imu_geometries;
  std::map<int, LidarGeometry::Ptr> lidar_geometries;

  // Ceres
  ceres::Problem::Options prob_options;
  std::shared_ptr<ceres::Problem> problem;
  std::map<ceres::ResidualBlockId, CeresFactor::Ptr> cost_functions;
  PoseManifold pose_plus;
  TiltManifold tilt_plus;

  CalibProblem();
  virtual ~CalibProblem() = default;

  /**
   * Load the calibration config `config_path`: the targets, the cameras, the
   * IMU and the LiDARs, and their data
   */
  virtual Status load(const std::string &config_path);

  //////////////////////////////////////////////////////////////////////////////
  // SETUP METHODS                                                            //
  //////////////////////////////////////////////////////////////////////////////

  /** Setup Solver */
  void setup_solver();

  //////////////////////////////////////////////////////////////////////////////
  // LOAD METHODS                                                             //
  //////////////////////////////////////////////////////////////////////////////

  /**
   * Load the camera data, detect the targets in the images of the camera, or
   * load the detections of a previous run
   */
  Status load_camera_data(const int camera_id);

  /** Load IMU Data */
  Status load_imu_data(const int imu_id);

  /** Load the scans of `lidar_id`, `<data_path>/lidar<i>/data/<ts>.pcd` */
  Status load_lidar_data(const int lidar_id);

  //////////////////////////////////////////////////////////////////////////////
  // CAMERA METHODS                                                           //
  //////////////////////////////////////////////////////////////////////////////

  /** Add Camera, an error if there is no such model, see `CameraGeometry` */
  Status add_camera(const int camera_id,
                    const std::string &camera_model,
                    const Vec2i &resolution,
                    const VecX &intrinsic,
                    const Vec7 &extrinsic);

  /** Add camera measurement */
  void add_camera_measurement(const timestamp_t ts,
                              const int camera_id,
                              const CalibTarget::Ptr &calib_target);

  /** Check if we have a camera measurement already */
  bool has_camera_measurement(const timestamp_t ts,
                              const int camera_id,
                              const int target_id) const;

  /** Get number of cameras */
  int get_num_cameras() const;

  /** Get all camera data */
  std::map<int, CalibTarget::Data> &get_all_camera_data();

  /** Get camera data */
  CalibTarget::Data &get_camera_data(const int camera_id);

  /** Get camera geometries */
  std::map<int, CameraGeometry::Ptr> &get_all_camera_geometries();

  /** Get camera geometry */
  CameraGeometry::Ptr &get_camera_geometry(const int camera_id);

  /** Check that there are cameras, targets and camera data to calibrate */
  Status check_data() const;

  /** Initialize camera intrinsic */
  Status initialize_camera_intrinsics();

  /** Initialize camera extrinsic */
  Status initialize_camera_extrinsics();

  //////////////////////////////////////////////////////////////////////////////
  // IMU METHODS                                                              //
  //////////////////////////////////////////////////////////////////////////////

  /** Add Imu */
  void add_imu(const int imu_id,
               const ImuParams &imu_params,
               const Vec7 &extrinsic);

  /** Get number of IMUs */
  int get_num_imus() const;

  /** Get all IMU data */
  std::map<int, ImuBuffer> &get_all_imu_data();

  /** Get IMU data */
  ImuBuffer &get_imu_data(const int imu_id);

  /** Get IMU geometries */
  std::map<int, ImuGeometry::Ptr> &get_all_imu_geometries();

  /** Get IMU geometry */
  ImuGeometry::Ptr &get_imu_geometry(const int imu_id);

  //////////////////////////////////////////////////////////////////////////////
  // LIDAR METHODS                                                            //
  //////////////////////////////////////////////////////////////////////////////

  /** Add the LiDAR `lidar_id` with its `extrinsic`, and its scale, fixed */
  void add_lidar(const int lidar_id, const Vec7 &extrinsic);

  /** Add a scan of the LiDAR `lidar_id` */
  void add_lidar_measurement(const int lidar_id, const LidarScan::Ptr &scan);

  /** Get number of LiDARs */
  int get_num_lidars() const;

  /** Get the scans of the LiDAR `lidar_id`, by timestamp */
  std::map<timestamp_t, LidarScan::Ptr> &get_lidar_data(const int lidar_id);

  /** Get LiDAR geometry */
  LidarGeometry::Ptr &get_lidar_geometry(const int lidar_id);

  //////////////////////////////////////////////////////////////////////////////
  // CALIBRATION TARGET METHODS                                               //
  //////////////////////////////////////////////////////////////////////////////

  /**
   * Add calibration target, `points` are the target points (point id -> p_T).
   * Target ids must be unique across the targets of all types.
   */
  void add_target(const int target_id,
                  const std::map<int, Vec3> &points,
                  const Vec7 &extrinsic);

  /** Add calibration target of any type, the config is copied */
  void add_target(const CalibTargetConfig &config, const Vec7 &extrinsic);

  /** Set target pose */
  void set_target_pose(const Mat4 &pose);

  /** Get target pose */
  Vec7 &get_target_pose();

  /** Get target pose pointer */
  double *get_target_pose_ptr();

  /** Get number of targets */
  int get_num_targets() const;

  /** Get calibration target geometries */
  std::map<int, CalibTargetGeometry::Ptr> &get_all_target_geometries();

  /** Get calibration target geometry */
  CalibTargetGeometry::Ptr &get_target_geometry(const int target_id);

  /** Get target point */
  Vec3 &get_target_point(const int target_id, const int point_id);

  //////////////////////////////////////////////////////////////////////////////
  // POSE METHODS                                                             //
  //////////////////////////////////////////////////////////////////////////////

  /** Add pose */
  void add_pose(const timestamp_t ts, const Mat4 &pose);

  /** Get pose */
  Vec7 &get_pose(const timestamp_t ts);

  /** Get pose pointer  */
  double *get_pose_ptr(const timestamp_t ts);

  //////////////////////////////////////////////////////////////////////////////
  // VELOCITY AND IMU BIASES METHODS                                          //
  //////////////////////////////////////////////////////////////////////////////

  /** Add velocity v_WS */
  void add_velocity(const timestamp_t ts, const Vec3 &v_WS);

  /** Get velocity pointer */
  double *get_velocity_ptr(const timestamp_t ts);

  /** Add the accelerometer and gyroscope biases */
  void add_imu_biases(const timestamp_t ts,
                      const ImuBiases &biases = ImuBiases());

  /** Get the accelerometer bias pointer */
  double *get_bias_acc_ptr(const timestamp_t ts);

  /** Get the gyroscope bias pointer */
  double *get_bias_gyr_ptr(const timestamp_t ts);

  //////////////////////////////////////////////////////////////////////////////
  // TIME-DELAY METHODS                                                       //
  //////////////////////////////////////////////////////////////////////////////

  /** Add time delay */
  void add_time_delay();

  /** Get time delay pointer */
  double *get_time_delay_ptr();

  //////////////////////////////////////////////////////////////////////////////
  // CERES                                                                    //
  //////////////////////////////////////////////////////////////////////////////

  /** Add factor, returns its residual block id in the ceres problem */
  ceres::ResidualBlockId add_residual_block(const Factor::Ptr &factor);

  /** Remove the residual block of a factor from the ceres problem */
  void remove_residual_block(const ceres::ResidualBlockId id);

  //////////////////////////////////////////////////////////////////////////////
  // MISC METHODS                                                             //
  //////////////////////////////////////////////////////////////////////////////

  /** Print settings */
  void print_settings(FILE *fp) const;

  /** Print calibration target configs */
  void print_calib_target_configs(FILE *fp) const;

  /** Print target geometries */
  void print_target_geometries(FILE *fp, const bool max_digits = false) const;

  /** Print camera geometries */
  void print_camera_geometries(FILE *fp, const bool max_digits = false) const;

  /** Print IMU geometries */
  void print_imu_geometries(FILE *fp, const bool max_digits = false) const;

  /** Print LiDAR geometries */
  void print_lidar_geometries(FILE *fp, const bool max_digits = false) const;

  /** Print time delay */
  void print_time_delay(FILE *fp) const;

  /** Print target points */
  void print_target_points(FILE *fp) const;

  /** Print summary */
  void print_summary(FILE *fp, const bool max_digits = false) const;

  /** Save results */
  Status save_results(const std::string &save_path) const;
};

} // namespace cartesian
