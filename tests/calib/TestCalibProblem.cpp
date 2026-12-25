#include <fstream>

#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "calib/CalibProblem.hpp"
#include "core/Transform.hpp"

#define TEST_CONFIG TEST_DATA "/calib_camera.yaml"

namespace cartesian {

TEST(CalibProblem, load) {
  CalibProblem calib;
  ASSERT_OK(calib.load(TEST_CONFIG));
  ASSERT_EQ(calib.get_num_cameras(), 2);
}

TEST(CalibProblem, load_missing_config) {
  CalibProblem calib;
  ASSERT_NOT_OK(calib.load(TEST_DATA "/does_not_exist.yaml"));
}

TEST(CalibProblem, lidar) {
  CalibProblem calib;
  const Mat4 T_C0L = tf(Mat3::Identity(), Vec3{0.1, 0.2, 0.3});
  calib.add_lidar(0, tf_vec(T_C0L));
  ASSERT_EQ(calib.get_num_lidars(), 1);
  ASSERT_EQ(calib.lidar_geometries.size(), 1);
  const auto &lidar = calib.get_lidar_geometry(0);
  ASSERT_NEAR((tf(lidar->extrinsic) - T_C0L).norm(), 0.0, 1e-9);

  // The scans by timestamp
  auto scan = std::make_shared<LidarScan>();
  scan->ts = 100;
  scan->add(100, Vec3{1.0, 2.0, 3.0});
  calib.add_lidar_measurement(0, scan);
  ASSERT_EQ(calib.get_lidar_data(0).at(100), scan);
  ASSERT_EQ(calib.lidar_data.size(), 1);
}

TEST(CalibProblem, load_lidar) {
  // A config of a LiDAR and its scans
  const fs::path dir = fs::temp_directory_path() / "test_calib_lidar";
  fs::create_directories(dir / "lidar0" / "data");
  LidarScan scan;
  scan.ts = 100;
  scan.add(100, Vec3{1.0, 2.0, 3.0});
  ASSERT_OK(scan.save(dir / "lidar0" / "data" / "100.pcd"));
  const fs::path config = dir / "config.yaml";
  std::ofstream file(config);
  file << "data_path: \"" << dir.string() << "\"\n";
  file << "lidar0:\n";
  file << "  extrinsic: [0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 1.0]\n";
  file.close();

  CalibProblem calib;
  ASSERT_OK(calib.load(config));
  ASSERT_EQ(calib.get_num_lidars(), 1);
  const Vec3 r = tf_trans(tf(calib.get_lidar_geometry(0)->extrinsic));
  ASSERT_NEAR((r - Vec3{0.1, 0.2, 0.3}).norm(), 0.0, 1e-9);
  ASSERT_EQ(calib.get_lidar_data(0).size(), 1);
  ASSERT_EQ(calib.get_lidar_data(0).at(100)->points.size(), 1);

  // No scans
  fs::remove_all(dir / "lidar0");
  CalibProblem no_scans;
  ASSERT_EQ(no_scans.load(config).code, Status::NOT_FOUND);
  fs::remove_all(dir);
}

} // namespace cartesian
