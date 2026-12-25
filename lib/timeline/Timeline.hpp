#pragma once

#include <set>

#include <opencv2/core.hpp>

#include "../calib/CalibTarget.hpp"
#include "../core/DataType.hpp"
#include "../lidar/LidarScan.hpp"

#include "TimelineEvent.hpp"

namespace cartesian {

/**
 * The events of the sensors, images, IMU measurements, calibration targets and
 * LiDAR scans, ordered by timestamp.
 *
 *     Timeline timeline;
 *     timeline.add(ts, camera_id, image_path); // Camera
 *     timeline.add(ts, acc, gyr);              // IMU
 *     timeline.add(ts, camera_id, target);     // Calibration target
 *     timeline.add(ts, lidar_id, scan);        // LiDAR scan
 *
 *     // The events in the order of their timestamps
 *     for (const timestamp_t ts : timeline.timestamps) {
 *       for (TimelineEvent *event : timeline.getEvents(ts)) {
 *         ...
 *       }
 *     }
 */
struct Timeline {
  std::set<timestamp_t> timestamps;
  std::multimap<timestamp_t, TimelineEvent *> data;

  virtual ~Timeline();

  /** Add camera event **/
  void add(const timestamp_t &ts,
           const int camera_id,
           const std::string &image_path);

  /** Add camera event **/
  void add(const timestamp_t &ts, const int camera_id, const cv::Mat &image);

  /** Add imu event **/
  void add(const timestamp_t &ts, const Vec3 &acc, const Vec3 &gyr);

  /** Add calibration target event **/
  void add(const timestamp_t &ts,
           const int camera_id,
           const CalibTarget::Ptr &calib_target);

  /** Add LiDAR event **/
  void add(const timestamp_t &ts,
           const int lidar_id,
           const LidarScan::Ptr &scan);

  /** Get number of events **/
  int getNumEvents(const timestamp_t &ts);

  /** Get events **/
  std::vector<TimelineEvent *> getEvents(const timestamp_t &ts) const;
};

} // namespace cartesian
