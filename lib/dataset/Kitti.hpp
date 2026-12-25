#pragma once

/**
 * Kitti: loading the raw sequences of the KITTI dataset, the cameras, the oxts
 * GPS and IMU, the Velodyne and the calibration.
 *
 * Contents:
 *
 * - Logging:
 *   - `KITTI_LOG`: Print a message with the file, line and function
 *
 * - Sensors:
 *   - `KittiCamera`: Timestamps and image paths of a camera
 *   - `KittiOxts`: GPS and IMU measurements
 *   - `KittiVelodyne`: Timestamps and point cloud paths
 *
 * - Calibration:
 *   - `KittiCalib`: Camera, IMU and Velodyne calibration
 *
 * - Sequences:
 *   - `KittiRaw`: Sensors and calibration of a raw sequence
 *
 * Examples:
 *
 *     KittiRaw raw;
 *     const fs::path date_dir = "/data/kitti/2011_09_26";
 *     RETURN_IF_ERROR(raw.load(date_dir, "2011_09_26_drive_0001_sync"));
 *     const auto &image_paths = raw.image_00->image_paths;
 *
 *     const auto &pcd = raw.velodyne->pcd_paths[0];
 *     ASSIGN_OR_RETURN(const auto points, KittiVelodyne::load_points(pcd));
 */

#include <array>
#include <assert.h>
#include <filesystem>
#include <inttypes.h>
#include <memory>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <string.h>
#include <time.h>
#include <vector>

#include "../core/DataType.hpp"
#include "../core/Macros.hpp"
#include "../core/StatusOr.hpp"

namespace cartesian {

namespace fs = std::filesystem;

/*******************************************************************************
 * LOGGING
 ******************************************************************************/

#ifndef KITTI_LOG
#define KITTI_LOG(...)                                                         \
  do {                                                                         \
    fprintf(stderr,                                                            \
            "[KITTI_LOG] [%s:%d:%s()]: ",                                      \
            __FILE__,                                                          \
            __LINE__,                                                          \
            __func__);                                                         \
    fprintf(stderr, __VA_ARGS__);                                              \
  } while (0);
#endif

/*******************************************************************************
 * SENSORS
 ******************************************************************************/

/**
 * Camera of a KITTI raw sequence: the timestamps and paths of its images.
 *
 *     KittiCamera image_00;
 *     RETURN_IF_ERROR(image_00.load(seq_dir / "image_00"));
 *     const cv::Mat image = cv::imread(image_00.image_paths[0]);
 */
struct KittiCamera {
  using Ptr = std::shared_ptr<KittiCamera>;

  std::vector<int64_t> timestamps;
  std::vector<fs::path> image_paths;

  /** Load the camera data of `data_dir`, e.g. image_00 */
  Status load(const fs::path &data_dir);
};

/**
 * GPS and IMU of a KITTI raw sequence, the oxts measurements: position,
 * attitude, velocities, accelerations, angular rates and satellite tracking.
 *
 *     KittiOxts oxts;
 *     RETURN_IF_ERROR(oxts.load(seq_dir / "oxts"));
 *     const double lat = oxts.lat[0]; // At oxts.timestamps[0] [deg]
 */
struct KittiOxts {
  using Ptr = std::shared_ptr<KittiOxts>;

  // Timestamps
  std::vector<int64_t> timestamps;

  // GPS
  std::vector<double> lat; // Latitude [deg]
  std::vector<double> lon; // Longitude [deg]
  std::vector<double> alt; // Altitude [m]

  // Attitude
  std::vector<double> roll;  // Roll [rad]
  std::vector<double> pitch; // Pitch [rad]
  std::vector<double> yaw;   // Yaw [rad]

  // Velocity
  std::vector<double> vn; // Velocity towards north [m/s]
  std::vector<double> ve; // Velocity towards east [m/s]
  std::vector<double> vf; // Forward velocity [m/s]
  std::vector<double> vl; // Leftward velocity [m/s]
  std::vector<double> vu; // Upward velocity [m/s]

  // Acceleration
  std::vector<double> ax; // Acceleration in x [m/s^2]
  std::vector<double> ay; // Acceleration in y [m/s^2]
  std::vector<double> az; // Acceleration in z [m/s^2]
  std::vector<double> af; // Forward acceleration [m/s^2]
  std::vector<double> al; // Leftward acceleration [m/s^2]
  std::vector<double> au; // Upward acceleration [m/s^2]

  // Angular velocity
  std::vector<double> wx; // Angular rate around x [rad/s]
  std::vector<double> wy; // Angular rate around y [rad/s]
  std::vector<double> wz; // Angular rate around z [rad/s]
  std::vector<double> wf; // Angular rate around foward axis [rad/s]
  std::vector<double> wl; // Angular rate around left axis [rad/s]
  std::vector<double> wu; // Angular rate around up axis [rad/s]

  // Satellite tracking data
  std::vector<double> pos_accuracy; // Position accuracy [north / east in m]
  std::vector<double> vel_accuracy; // Velocity accuracy [north / east in m/s]
  std::vector<int> navstat;         // Navigation status
  std::vector<int> numsats;         // Number of satelllites tracked by GPS
  std::vector<int> posmode;         // Position mode
  std::vector<int> velmode;         // Velocity mode
  std::vector<int> orimode;         // Orientation mode

  /** Load the oxts data of `data_dir` */
  Status load(const fs::path &data_dir);
};

/**
 * Velodyne of a KITTI raw sequence: the timestamps of its scans and the paths
 * of their point clouds.
 *
 *     KittiVelodyne velodyne;
 *     RETURN_IF_ERROR(velodyne.load(seq_dir / "velodyne_points"));
 *     const auto &pcd = velodyne.pcd_paths[0];
 *     ASSIGN_OR_RETURN(const auto points, KittiVelodyne::load_points(pcd));
 */
struct KittiVelodyne {
  using Ptr = std::shared_ptr<KittiVelodyne>;

  std::vector<int64_t> timestamps;
  std::vector<int64_t> timestamps_start;
  std::vector<int64_t> timestamps_end;
  std::vector<fs::path> pcd_paths;

  /** Load the Velodyne data of `data_dir`, e.g. velodyne_points */
  Status load(const fs::path &data_dir);

  /** Load the points, x y z intensity, of a .bin or .txt pcd file */
  static StatusOr<std::vector<std::array<float, 4>>>
  load_points(const fs::path &pcd_path);
};

/*******************************************************************************
 * CALIBRATION
 ******************************************************************************/

/**
 * Calibration of a KITTI raw date: the intrinsics, rectification and extrinsics
 * of the cameras, and the IMU to Velodyne and Velodyne to camera extrinsics.
 *
 *     KittiCalib calib;
 *     RETURN_IF_ERROR(calib.load("/data/kitti/2011_09_26"));
 *     calib.print();
 */
struct KittiCalib {
  using Ptr = std::shared_ptr<KittiCalib>;

  std::string calib_time_cam_to_cam;
  std::string calib_time_imu_to_velo;
  std::string calib_time_velo_to_cam;
  double corner_dist;

  double S_00[2];       // Image size [pixels]
  double K_00[9];       // Camera 0 intrinsics
  double D_00[5];       // Camera 0 distortion coefficients
  double R_00[9];       // Rotation from camera 0 to camera 0
  double T_00[3];       // Translation from camera 0 to camera 0
  double S_rect_00[2];  // Image size after rectifcation [pixels]
  double R_rect_00[9];  // Rotation after rectification
  double P_rect_00[12]; // Projection matrix after rectification

  double S_01[2];       // Image size [pixels]
  double K_01[9];       // Camera 1 intrinsics
  double D_01[5];       // Camera 1 distortion coefficients
  double R_01[9];       // Rotation from camera 0 to camera 1
  double T_01[3];       // Translation from camera 0 to camera 1
  double S_rect_01[2];  // Image size after rectifcation [pixels]
  double R_rect_01[9];  // Rotation after rectification
  double P_rect_01[12]; // Projection matrix after rectification

  double S_02[2];       // Image size [pixels]
  double K_02[9];       // Camera 2 intrinsics
  double D_02[5];       // Camera 2 distortion coefficients
  double R_02[9];       // Rotation from camera 0 to camera 2
  double T_02[3];       // Translation from camera 0 to camera 2
  double S_rect_02[2];  // Image size after rectifcation [pixels]
  double R_rect_02[9];  // Rotation after rectification
  double P_rect_02[12]; // Projection matrix after rectification

  double S_03[2];       // Image size [pixels]
  double K_03[9];       // Camera 3 intrinsics
  double D_03[5];       // Camera 3 distortion coefficients
  double R_03[9];       // Rotation from camera 0 to camera 3
  double T_03[3];       // Translation from camera 0 to camera 3
  double S_rect_03[2];  // Image size after rectifcation [pixels]
  double R_rect_03[9];  // Rotation after rectification
  double P_rect_03[12]; // Projection matrix after rectification

  double R_velo_imu[9]; // Rotation from imu to velodyne
  double T_velo_imu[3]; // Translation from imu to velodyne

  double R_cam_velo[9]; // Rotation from velodyne to camera
  double T_cam_velo[3]; // Translation from velodyne to camera
  double delta_f[2];
  double delta_c[2];

  /** Load the calibration files of `data_dir` */
  Status load(const fs::path &data_dir);

  void print();
};

/*******************************************************************************
 * SEQUENCES
 ******************************************************************************/

/**
 * A KITTI raw sequence: its cameras, oxts and Velodyne, and the calibration of
 * its date.
 *
 *     KittiRaw raw;
 *     const fs::path date_dir = "/data/kitti/2011_09_26";
 *     RETURN_IF_ERROR(raw.load(date_dir, "2011_09_26_drive_0001_sync"));
 *     const auto &image_paths = raw.image_00->image_paths;
 */
struct KittiRaw {
  std::string seq_name;
  KittiCamera::Ptr image_00;
  KittiCamera::Ptr image_01;
  KittiCamera::Ptr image_02;
  KittiCamera::Ptr image_03;
  KittiOxts::Ptr oxts;
  KittiVelodyne::Ptr velodyne;
  KittiCalib::Ptr calib;

  /** Load the sequence `seq_name` of `data_dir` */
  Status load(const fs::path &data_dir, const std::string &seq_name);
};

} // namespace cartesian
