#include "LidarEvent.hpp"

namespace cartesian {

LidarEvent::LidarEvent(const timestamp_t ts,
                       const int lidar_id,
                       const LidarScan::Ptr &scan)
    : TimelineEvent{"LidarEvent", ts}, lidar_id{lidar_id}, scan{scan} {}

} // namespace cartesian
