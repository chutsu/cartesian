#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include "../AssertStatus.hpp"

#include "lidar/LidarScan.hpp"

namespace cartesian {

TEST(LidarScan, save_and_load) {
  const fs::path dir = fs::temp_directory_path() / "test_lidar_scan";
  fs::create_directories(dir);
  const fs::path path = dir / "1403636579763555584.pcd";

  LidarScan scan;
  scan.ts = 1403636579763555584;
  scan.add(scan.ts, Vec3{1.0, 2.0, 3.0}, 10.0);
  scan.add(scan.ts + 99999999, Vec3{-4.0, 5.5, 0.25}, 200.0);
  ASSERT_OK(scan.save(path));

  // The timestamp is the name of the file, the points keep their times
  const auto loaded = LidarScan::load(path);
  ASSERT_OK(loaded);
  const auto &l = *loaded;
  ASSERT_EQ(l->ts, scan.ts);
  ASSERT_EQ(l->points.size(), 2);
  ASSERT_EQ(l->timestamps, scan.timestamps);
  ASSERT_NEAR((l->points[1] - scan.points[1]).norm(), 0.0, 1e-6);
  ASSERT_NEAR(l->intensities[1], 200.0, 1e-6);
  fs::remove_all(dir);
}

TEST(LidarScan, load_without_times) {
  const fs::path dir = fs::temp_directory_path() / "test_lidar_scan_no_t";
  fs::create_directories(dir);
  const fs::path path = dir / "1000.pcd";

  // A file of x y z intensity, the points get the timestamp of the scan
  pcl::PointCloud<pcl::PointXYZI> cloud;
  pcl::PointXYZI p;
  p.x = 1.0;
  p.y = 2.0;
  p.z = 3.0;
  p.intensity = 50.0;
  cloud.push_back(p);
  cloud.push_back(p);
  ASSERT_EQ(pcl::io::savePCDFileBinary(path.string(), cloud), 0);

  const auto loaded = LidarScan::load(path);
  ASSERT_OK(loaded);
  const std::vector<timestamp_t> expected{1000, 1000};
  ASSERT_EQ((*loaded)->timestamps, expected);
  ASSERT_NEAR((*loaded)->intensities[0], 50.0, 1e-6);
  fs::remove_all(dir);
}

TEST(LidarScan, errors) {
  const auto missing = LidarScan::load("/does/not/exist.pcd");
  ASSERT_EQ(missing.status.code, Status::NOT_FOUND);

  // A file that is not named after its timestamp
  const fs::path dir = fs::temp_directory_path() / "test_lidar_scan_errors";
  fs::create_directories(dir);
  LidarScan scan;
  scan.add(0, Vec3{1.0, 2.0, 3.0});
  ASSERT_OK(scan.save(dir / "scan.pcd"));
  const auto unnamed = LidarScan::load(dir / "scan.pcd");
  ASSERT_EQ(unnamed.status.code, Status::PARSE_ERROR);

  // No points to save
  const Status empty = LidarScan{}.save(dir / "0.pcd");
  ASSERT_EQ(empty.code, Status::INVALID_ARGUMENT);

  // A point without a time
  scan.points.push_back(Vec3{4.0, 5.0, 6.0});
  const Status no_time = scan.save(dir / "0.pcd");
  ASSERT_EQ(no_time.code, Status::INVALID_ARGUMENT);

  // A point before the scan, and one too long after it
  LidarScan before;
  before.ts = 100;
  before.add(99, Vec3{1.0, 2.0, 3.0});
  ASSERT_EQ(before.save(dir / "100.pcd").code, Status::OUT_OF_RANGE);
  LidarScan after;
  after.add(5000000000, Vec3{1.0, 2.0, 3.0});
  ASSERT_EQ(after.save(dir / "0.pcd").code, Status::OUT_OF_RANGE);
  fs::remove_all(dir);
}

} // namespace cartesian
