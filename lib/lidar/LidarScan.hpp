#pragma once

#include <memory>
#include <vector>

#include "../core/DataType.hpp"
#include "../core/StatusOr.hpp"

namespace cartesian {

/**
 * A scan of a LiDAR: its points p_L in the LiDAR frame, the intensity of each
 * point if the LiDAR measures it, and its timestamp. A scan is saved as a
 * `.pcd` file named after its timestamp, `<timestamp>.pcd`, like the images
 * of a camera, e.g. `lidar0/data/1403636579763555584.pcd`.
 *
 *     auto scan = std::make_shared<LidarScan>();
 *     scan->ts = ts;
 *     scan->points.push_back(Vec3{1.0, 2.0, 3.0});
 *     RETURN_IF_ERROR(scan->save(dir / "1403636579763555584.pcd"));
 *
 *     ASSIGN_OR_RETURN(const auto loaded, LidarScan::load(pcd_path));
 */
struct LidarScan {
  using Ptr = std::shared_ptr<LidarScan>;

  timestamp_t ts = 0;              ///< Timestamp [ns]
  Vec3s points;                    ///< Points p_L in the LiDAR frame [m]
  std::vector<double> intensities; ///< Intensity of each point, or empty

  /** Load the scan of `pcd_path`, its timestamp is the name of the file */
  static StatusOr<LidarScan::Ptr> load(const fs::path &pcd_path);

  /** Save the scan to `pcd_path`, with zero intensities if there are none */
  Status save(const fs::path &pcd_path) const;
};

} // namespace cartesian
