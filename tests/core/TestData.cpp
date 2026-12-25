#include <fstream>
#include <list>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "core/Data.hpp"
#include "core/Transform.hpp"

namespace cartesian {

/** Path of the temporary file `name` */
static std::string tmp_path(const std::string &name) {
  return (fs::temp_directory_path() / name).string();
}

TEST(Data, binary_parsing) {
  const uint8_t data[4] = {0x01, 0x02, 0xFF, 0xFF};
  ASSERT_EQ(uint8(data, 0), 1);
  ASSERT_EQ(int8(data, 2), -1);
  ASSERT_EQ(uint16(data, 0), 0x0201); // Little endian
  ASSERT_EQ(int16(data, 2), -1);
  ASSERT_EQ(uint32(data, 0), 0xFFFF0201);
  ASSERT_EQ(int32(data, 0), (int32_t) 0xFFFF0201);
}

TEST(Data, replace) {
  ASSERT_EQ(replace("a-b-c", "-", "+"), "a+b+c");
  ASSERT_EQ(replace("abc", "x", "y"), "abc");
}

TEST(Data, csv2mat_and_mat2csv) {
  const auto path = tmp_path("test_mat2csv.csv");
  MatX A(2, 3);
  A << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0;
  ASSERT_EQ(mat2csv(path, A), 0);
  ASSERT_EQ(csv_rows(path), 2);
  ASSERT_EQ(csv_cols(path), 3);

  MatX B;
  ASSERT_EQ(csv2mat(path, false, B), 0);
  ASSERT_NEAR((A - B).norm(), 0.0, 1e-9);
  ASSERT_EQ(csv2mat("/does/not/exist.csv", false, B), -1);
  ASSERT_EQ(csv_rows("/does/not/exist.csv"), -1);
  ASSERT_EQ(csv_rows(std::string{"/does/not/exist.csv"}), -1);
  ASSERT_EQ(csv_cols("/does/not/exist.csv"), -1);
  fs::remove(path);
}

TEST(Data, csv2vec) {
  const auto path = tmp_path("test_csv2vec.csv");
  {
    std::ofstream file{path};
    file << "value\n1.5\n2.5\n";
  }
  VecX v;
  ASSERT_EQ(csv2vec(path, true, v), 0);
  ASSERT_EQ(v.size(), 2);
  ASSERT_DOUBLE_EQ(v(0), 1.5);
  ASSERT_DOUBLE_EQ(v(1), 2.5);
  fs::remove(path);
}

TEST(Data, all_true) {
  ASSERT_TRUE(all_true({true, true}));
  ASSERT_FALSE(all_true({true, false}));
}

TEST(Data, vector_helpers) {
  std::vector<int> x{1, 2, 3};
  pop_front(x);
  ASSERT_EQ(x, (std::vector<int>{2, 3}));

  extend(x, std::vector<int>{4, 5});
  ASSERT_EQ(x, (std::vector<int>{2, 3, 4, 5}));
  ASSERT_EQ(slice(x, 1, 3), (std::vector<int>{3, 4, 5})); // Inclusive
}

TEST(Data, lookup) {
  std::map<int, std::string> map{{1, "one"}};
  ASSERT_EQ(*lookup(map, 1), "one");
  ASSERT_EQ(lookup(map, 2), nullptr);
}

TEST(Data, set_operations) {
  const std::set<int> a{1, 2, 3};
  const std::set<int> b{2, 3, 4};
  ASSERT_EQ(set_union(a, b), (std::set<int>{1, 2, 3, 4}));
  ASSERT_EQ(set_diff(a, b), (std::set<int>{1}));
  ASSERT_EQ(set_symmetric_diff(a, b), (std::set<int>{1, 4}));

  // Also of sorted vectors
  const std::vector<int> u{1, 2, 3};
  const std::vector<int> v{2, 3, 4};
  ASSERT_EQ(set_symmetric_diff(u, v), (std::vector<int>{1, 4}));

  const std::list<std::vector<int>> vecs{{1, 2, 3}, {2, 3, 4}, {3, 2}};
  ASSERT_EQ(intersection(vecs), (std::set<int>{2, 3}));
}

TEST(Data, save_and_load_poses) {
  const auto path = tmp_path("test_save_poses.csv");
  const timestamps_t ts{1, 2};
  const Mat4 T0 = tf(euler321(Vec3{0.1, 0.2, 0.3}), Vec3{1.0, 2.0, 3.0});
  const Mat4 T1 = tf(euler321(Vec3{-0.1, 0.0, 0.5}), Vec3{4.0, 5.0, 6.0});
  ASSERT_OK(save_poses(path, ts, Mat4s{T0, T1}));

  timestamps_t loaded_ts;
  Mat4s loaded;
  ASSERT_OK(load_poses(path, loaded_ts, loaded));
  ASSERT_EQ(loaded_ts, ts);
  ASSERT_EQ(loaded.size(), 2);
  ASSERT_NEAR((loaded[0] - T0).norm(), 0.0, 1e-5);
  ASSERT_NEAR((loaded[1] - T1).norm(), 0.0, 1e-5);

  // The first pose
  const auto first = load_pose(path);
  ASSERT_OK(first);
  ASSERT_NEAR((*first - T0).norm(), 0.0, 1e-5);
  fs::remove(path);
}

TEST(Data, load_poses_errors) {
  timestamps_t ts;
  Mat4s poses;
  ASSERT_NOT_OK(load_poses("/does/not/exist.csv", ts, poses));
  ASSERT_NOT_OK(load_pose("/does/not/exist.csv"));

  // A line that is not a pose
  const auto path = tmp_path("test_load_poses_bad.csv");
  {
    std::ofstream file{path};
    file << "#ts,rx,ry,rz,qx,qy,qz,qw\n1,2,3\n";
  }
  ASSERT_NOT_OK(load_poses(path, ts, poses));

  // Only the header
  {
    std::ofstream file{path};
    file << "#ts,rx,ry,rz,qx,qy,qz,qw\n";
  }
  ASSERT_NOT_OK(load_pose(path));
  fs::remove(path);
}

TEST(Data, save_errors) {
  // The directory does not exist
  const std::string path = "/does/not/exist.csv";
  const timestamps_t ts{1};
  ASSERT_NOT_OK(save_data(path, ts, Vec3s{Vec3::Zero()}));
  ASSERT_NOT_OK(save_data(path, ts, Quats{Quat::Identity()}));
  ASSERT_NOT_OK(save_features(path, Vec3s{Vec3::Zero()}));
  ASSERT_NOT_OK(save_poses(path, ts, Mat4s{Mat4::Identity()}));
  ASSERT_NOT_OK(save_extrinsics(path, Mat4::Identity()));
  const Vec3s v{Vec3::Zero()};
  ASSERT_NOT_OK(save_imu_data(path, ts, v, v));
}

TEST(Data, save_data) {
  const auto path = tmp_path("test_save_data.csv");
  ASSERT_OK(save_data(path, timestamps_t{7}, Vec3s{Vec3{1.0, 2.0, 3.0}}));
  std::ifstream file{path};
  std::string line;
  std::getline(file, line);
  ASSERT_EQ(line, "7,1,2,3");
  fs::remove(path);
}

} // namespace cartesian
