#pragma once

#include "../core/DataType.hpp"
#include "../lidar/LidarScan.hpp"

#include "TimelineEvent.hpp"

namespace cartesian {

/**
 * A scan of the LiDAR `lidar_id` at a timestamp, added with
 * `Timeline::add(ts, lidar_id, scan)`. The scan is shared, the timeline does
 * not copy its points.
 *
 *     ASSIGN_OR_RETURN(const auto scan, LidarScan::load(pcd_path));
 *     timeline.add(scan->ts, 0, scan);
 *
 *     if (auto lidar = dynamic_cast<LidarEvent *>(event)) {
 *       calib.add_lidar_measurement(lidar->lidar_id, lidar->scan);
 *     }
 */
struct LidarEvent : TimelineEvent {
  int lidar_id;        ///< LiDAR of the scan
  LidarScan::Ptr scan; ///< Points of the scan

  LidarEvent(const timestamp_t ts,
             const int lidar_id,
             const LidarScan::Ptr &scan);
};

} // namespace cartesian
