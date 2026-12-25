#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "lidar/LidarScan.hpp"

namespace cartesian {

TEST(LidarScan, save_and_load) {
  const fs::path dir = fs::temp_directory_path() / "test_lidar_scan";
  fs::create_directories(dir);
  const fs::path path = dir / "1403636579763555584.pcd";

  LidarScan scan;
  scan.ts = 1403636579763555584;
  scan.points = {Vec3{1.0, 2.0, 3.0}, Vec3{-4.0, 5.5, 0.25}};
  scan.intensities = {10.0, 200.0};
  ASSERT_OK(scan.save(path));

  // The timestamp is the name of the file
  const auto loaded = LidarScan::load(path);
  ASSERT_OK(loaded);
  const auto &l = *loaded;
  ASSERT_EQ(l->ts, scan.ts);
  ASSERT_EQ(l->points.size(), 2);
  ASSERT_NEAR((l->points[1] - scan.points[1]).norm(), 0.0, 1e-6);
  ASSERT_NEAR(l->intensities[1], 200.0, 1e-6);
  fs::remove_all(dir);
}

TEST(LidarScan, errors) {
  const auto missing = LidarScan::load("/does/not/exist.pcd");
  ASSERT_EQ(missing.status.code, Status::NOT_FOUND);

  // A file that is not named after its timestamp
  const fs::path dir = fs::temp_directory_path() / "test_lidar_scan_errors";
  fs::create_directories(dir);
  LidarScan scan;
  scan.points = {Vec3{1.0, 2.0, 3.0}};
  ASSERT_OK(scan.save(dir / "scan.pcd"));
  const auto unnamed = LidarScan::load(dir / "scan.pcd");
  ASSERT_EQ(unnamed.status.code, Status::PARSE_ERROR);

  // No points to save
  const Status empty = LidarScan{}.save(dir / "0.pcd");
  ASSERT_EQ(empty.code, Status::INVALID_ARGUMENT);
  fs::remove_all(dir);
}

} // namespace cartesian
