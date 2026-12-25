#pragma once

#include <memory>
#include <vector>

#include "../core/DataType.hpp"
#include "../core/StatusOr.hpp"

namespace cartesian {

/**
 * A scan of a LiDAR: its points p_L in the LiDAR frame, the timestamp of each
 * point, its intensity if the LiDAR measures it, and the timestamp of the
 * scan, the time of its first point. The LiDAR measures the points while it
 * sweeps, the timestamps of the points differ.
 *
 * A scan is saved as a `.pcd` file named after its timestamp,
 * `<timestamp>.pcd`, like the images of a camera, e.g.
 * `lidar0/data/1403636579763555584.pcd`. The time of each point is the field
 * `t` of the file, a `uint32` offset [ns] from the timestamp of the scan, as
 * the Ouster drivers save it. A file without `t` gives every point the
 * timestamp of the scan.
 *
 *     auto scan = std::make_shared<LidarScan>();
 *     scan->ts = ts;
 *     scan->add(ts + 1000, Vec3{1.0, 2.0, 3.0}); // A point 1 us later
 *     RETURN_IF_ERROR(scan->save(dir / "1403636579763555584.pcd"));
 *
 *     ASSIGN_OR_RETURN(const auto loaded, LidarScan::load(pcd_path));
 */
struct LidarScan {
  using Ptr = std::shared_ptr<LidarScan>;

  timestamp_t ts = 0;                  ///< Timestamp of the scan [ns]
  std::vector<timestamp_t> timestamps; ///< Timestamp of each point [ns]
  std::vector<Vec3> points;            ///< Points p_L in the LiDAR frame [m]
  std::vector<double> intensities;     ///< Intensity of each point, or empty

  /** Add the point `p_L` measured at `ts`, with an `intensity` */
  void add(const timestamp_t ts, const Vec3 &p_L, const double intensity = 0);

  /** Load the scan of `pcd_path`, its timestamp is the name of the file */
  static StatusOr<LidarScan::Ptr> load(const fs::path &pcd_path);

  /**
   * Save the scan to `pcd_path`, with zero intensities if there are none. An
   * error if a point is before the scan, or over 4.29 s after it, the
   * offsets do not fit in a `uint32`.
   */
  Status save(const fs::path &pcd_path) const;
};

} // namespace cartesian
