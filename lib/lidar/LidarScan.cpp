#include "LidarScan.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <limits>
#include <string>

#include <pcl/common/io.h>
#include <pcl/conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

/** A point of a `.pcd` file, with its time offset `t` [ns] */
struct EIGEN_ALIGN16 PcdPoint {
  PCL_ADD_POINT4D;
  float intensity;
  std::uint32_t t;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

// clang-format off
POINT_CLOUD_REGISTER_POINT_STRUCT(PcdPoint,
                                  (float, x, x)
                                  (float, y, y)
                                  (float, z, z)
                                  (float, intensity, intensity)
                                  (std::uint32_t, t, t))
// clang-format on

namespace cartesian {

void LidarScan::add(const timestamp_t ts,
                    const Vec3 &p_L,
                    const double intensity) {
  timestamps.push_back(ts);
  points.push_back(p_L);
  intensities.push_back(intensity);
}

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

  // Load the points, with their time offsets if the file has them
  pcl::PCLPointCloud2 blob;
  if (pcl::io::loadPCDFile(pcd_path.string(), blob) != 0) {
    return STATUS_ERROR(PARSE_ERROR, "Failed to load [%s]!", path);
  }
  const bool has_t = pcl::getFieldIndex(blob, "t") >= 0;
  const bool has_i = pcl::getFieldIndex(blob, "intensity") >= 0;
  pcl::PointCloud<PcdPoint> cloud;
  pcl::fromPCLPointCloud2(blob, cloud);

  auto scan = std::make_shared<LidarScan>();
  scan->ts = std::stoll(ts_str);
  for (const auto &p : cloud) {
    const timestamp_t ts = scan->ts + (has_t ? p.t : 0);
    scan->add(ts, Vec3{p.x, p.y, p.z}, has_i ? p.intensity : 0.0);
  }
  return scan;
}

Status LidarScan::save(const fs::path &pcd_path) const {
  const char *path = pcd_path.c_str();
  if (points.empty()) {
    return STATUS_ERROR(INVALID_ARGUMENT, "No points to save to [%s]!", path);
  }
  if (timestamps.size() != points.size()) {
    return STATUS_ERROR(INVALID_ARGUMENT, "Not a time per point [%s]!", path);
  }

  pcl::PointCloud<PcdPoint> cloud;
  const timestamp_t max_dt = std::numeric_limits<std::uint32_t>::max();
  for (size_t i = 0; i < points.size(); i++) {
    const timestamp_t dt = timestamps[i] - ts;
    if (timestamps[i] < ts || dt > max_dt) {
      return STATUS_ERROR(OUT_OF_RANGE, "Bad time of point %zu!", i);
    }

    PcdPoint p;
    p.x = points[i].x();
    p.y = points[i].y();
    p.z = points[i].z();
    p.intensity = intensities.empty() ? 0.0 : intensities[i];
    p.t = dt;
    cloud.push_back(p);
  }
  if (pcl::io::savePCDFileBinary(pcd_path.string(), cloud) != 0) {
    return STATUS_ERROR(IO_ERROR, "Failed to save [%s]!", path);
  }
  return {};
}

} // namespace cartesian
