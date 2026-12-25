#pragma once

/**
 * Euroc: loading the sequences and the calibration sequences of the EuRoC MAV
 * dataset.
 *
 * Contents:
 *
 * - Sensors:
 *   - `EurocImu`: IMU measurements and the IMU of a sensor.yaml
 *   - `EurocCamera`: Image paths and the camera of a sensor.yaml
 *   - `EurocGroundTruth`: Ground truth poses, velocities and biases
 *
 * - Sequences:
 *   - `EurocData`: Sensors, ground truth and timeline of a sequence
 *
 * - Calibration:
 *   - `EurocTarget`: Calibration target of a calibration sequence
 *   - `EurocCalib`: Sensors and target of a calibration sequence
 *
 * Examples:
 *
 *     EurocData data;
 *     RETURN_IF_ERROR(data.load("/data/euroc/V1_01"));
 *     for (const timestamp_t ts : data.timeline.timestamps) {
 *       ...
 *     }
 *
 *     EurocCalib calib;
 *     RETURN_IF_ERROR(calib.load("/data/euroc/imu_april"));
 *     const Timeline timeline = calib.timeline();
 */

#include <inttypes.h>
#include <libgen.h>
#include <string>

#include <opencv2/core.hpp>

#include "../core/DataType.hpp"
#include "../core/LinearAlgebra.hpp"
#include "../core/Status.hpp"
#include "../timeline/timeline.hpp"

namespace cartesian {

/*******************************************************************************
 * SENSORS
 ******************************************************************************/

/**
 * IMU of a EuRoC sequence: the measurements of its data.csv, and the IMU of its
 * sensor.yaml, the noise and the extrinsic `T_BS`.
 *
 *     EurocImu imu;
 *     RETURN_IF_ERROR(imu.load("/data/euroc/V1_01/mav0/imu0"));
 *     const Vec3 w = imu.w_B[0]; // Gyroscope measurement at imu.timestamps[0]
 */
struct EurocImu {
  // Data
  fs::path data_dir;
  timestamps_t timestamps;
  Vec3s w_B;
  Vec3s a_B;

  // Sensor properties
  std::string sensor_type;
  std::string comment;
  Mat4 T_BS = eye(4);
  double rate_hz = 0.0;
  double gyro_noise_density = 0.0;
  double gyro_random_walk = 0.0;
  double accel_noise_density = 0.0;
  double accel_random_walk = 0.0;

  /** Load the IMU data of `data_dir`, e.g. mav0/imu0 */
  Status load(const fs::path &data_dir);

  void print() const;
};

/**
 * Camera of a EuRoC sequence: the timestamps and paths of the images of its
 * data.csv, and the camera of its sensor.yaml.
 *
 *     EurocCamera cam0;
 *     RETURN_IF_ERROR(cam0.load("/data/euroc/V1_01/mav0/cam0"));
 *     const cv::Mat image = cv::imread(cam0.image_paths[0]);
 */
struct EurocCamera {
  // Data
  fs::path data_dir;
  timestamps_t timestamps;
  std::vector<std::string> image_paths;

  // Sensor properties
  std::string sensor_type;
  std::string comment;
  Mat4 T_BS = eye(4);
  double rate_hz = 0.0;
  Vec2i resolution;
  std::string camera_model;
  Vec4 intrinsics = zeros(4, 1);
  std::string distortion_model;
  Vec4 distortion_coefficients = zeros(4, 1);

  /**
   * Load the camera data of `data_dir`, e.g. mav0/cam0. The sensor.yaml of a
   * calibration sequence, `is_calib_data`, may not have the camera model.
   */
  Status load(const fs::path &data_dir, const bool is_calib_data = false);

  void print() const;
};

/**
 * Ground truth of a EuRoC sequence: the position, rotation and velocity of the
 * IMU in the frame of the motion capture, and the IMU biases.
 *
 *     const fs::path mav0 = "/data/euroc/V1_01/mav0";
 *     EurocGroundTruth gt;
 *     RETURN_IF_ERROR(gt.load(mav0 / "state_groundtruth_estimate0"));
 *     const Vec3 r = gt.p_RS_R[0]; // Position at gt.timestamps[0]
 */
struct EurocGroundTruth {
  // Data
  std::string data_dir;
  timestamps_t timestamps;
  Vec3s p_RS_R;
  Quats q_RS;
  Vec3s v_RS_R;
  Vec3s b_w_RS_S;
  Vec3s b_a_RS_S;

  /** Load the ground truth of `data_dir`, e.g. state_groundtruth_estimate0 */
  Status load(const fs::path &data_dir);
};

/*******************************************************************************
 * SEQUENCES
 ******************************************************************************/

/**
 * A EuRoC sequence: its IMU, cameras and ground truth, and the timeline of
 * their measurements.
 *
 *     EurocData data;
 *     RETURN_IF_ERROR(data.load("/data/euroc/V1_01"));
 *     for (const timestamp_t ts : data.timeline.timestamps) {
 *       ...
 *     }
 */
struct EurocData {
  fs::path data_path;

  EurocImu imu_data;
  EurocCamera cam0_data;
  EurocCamera cam1_data;
  EurocGroundTruth ground_truth;
  cv::Size image_size;

  timestamp_t ts_start = 0;
  timestamp_t ts_end = 0;
  timestamp_t ts_now = 0;
  long time_index = 0;
  long imu_index = 0;
  long frame_index = 0;

  std::map<timestamp_t, double> time;
  Timeline timeline;

  /** Load the sequence of `data_path`, the directory with mav0 */
  Status load(const fs::path &data_path);

  void reset();
  timestamp_t min_timestamp() const;
  timestamp_t max_timestamp() const;
};

/*******************************************************************************
 * CALIBRATION
 ******************************************************************************/

/**
 * Calibration target of a EuRoC calibration sequence, the AprilGrid of its
 * target yaml.
 *
 *     EurocTarget target;
 *     RETURN_IF_ERROR(target.load("/data/euroc/imu_april/april_6x6.yaml"));
 *     const int tag_rows = target.tag_rows;
 */
struct EurocTarget {
  fs::path file_path;

  std::string type;
  int tag_rows = 0;
  int tag_cols = 0;
  double tag_size = 0.0;
  double tag_spacing = 0.0;

  /** Load the calibration target config `target_file` */
  Status load(const fs::path &target_file);

  void print() const;
};

/**
 * A EuRoC calibration sequence: its IMU, cameras and calibration target.
 *
 *     EurocCalib calib;
 *     RETURN_IF_ERROR(calib.load("/data/euroc/imu_april"));
 *     const Timeline timeline = calib.timeline(); // Images and IMU data
 */
struct EurocCalib {
  // Settings
  fs::path data_path;
  bool imshow = false;

  // Data
  EurocImu imu_data;
  EurocCamera cam0_data;
  EurocCamera cam1_data;
  EurocTarget calib_target;
  cv::Size image_size;

  /** Load the calibration sequence of `data_path`, the directory with mav0 */
  Status load(const fs::path &data_path);

  Timeline timeline();
};

} // namespace cartesian
