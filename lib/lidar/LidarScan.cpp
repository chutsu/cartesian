#include "LidarScan.hpp"

#include <algorithm>
#include <cctype>
#include <string>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

namespace cartesian {

StatusOr<LidarScan::Ptr> LidarScan::load(const fs::path &pcd_path) {
  const char *path = pcd_path.c_str();
  if (fs::exists(pcd_path) == false) {
    return STATUS_ERROR(NOT_FOUND, "File not found [%s]!", path);
  }

  // The timestamp is the name of the file
  const std::string ts_str = pcd_path.stem();
  const auto is_digit = [](const char c) { return std::isdigit(c) != 0; };
  if (ts_str.empty() || !std::all_of(ts_str.begin(), ts_str.end(), is_digit)) {
    return STATUS_ERROR(PARSE_ERROR, "Bad timestamp of [%s]!", path);
  }

  // Load the points
  pcl::PointCloud<pcl::PointXYZI> cloud;
  if (pcl::io::loadPCDFile(pcd_path.string(), cloud) != 0) {
    return STATUS_ERROR(PARSE_ERROR, "Failed to load [%s]!", path);
  }

  auto scan = std::make_shared<LidarScan>();
  scan->ts = std::stoll(ts_str);
  for (const auto &p : cloud) {
    scan->points.emplace_back(p.x, p.y, p.z);
    scan->intensities.push_back(p.intensity);
  }
  return scan;
}

Status LidarScan::save(const fs::path &pcd_path) const {
  const char *path = pcd_path.c_str();
  if (points.empty()) {
    return STATUS_ERROR(INVALID_ARGUMENT, "No points to save to [%s]!", path);
  }

  pcl::PointCloud<pcl::PointXYZI> cloud;
  for (size_t i = 0; i < points.size(); i++) {
    pcl::PointXYZI p;
    p.x = points[i].x();
    p.y = points[i].y();
    p.z = points[i].z();
    p.intensity = intensities.empty() ? 0.0 : intensities[i];
    cloud.push_back(p);
  }
  if (pcl::io::savePCDFileBinary(pcd_path.string(), cloud) != 0) {
    return STATUS_ERROR(IO_ERROR, "Failed to save [%s]!", path);
  }
  return {};
}

} // namespace cartesian
