#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "core/YamlConfig.hpp"

namespace cartesian {

/** Write a test config to a temporary file, returns its path */
static std::string write_config() {
  const fs::path path = fs::temp_directory_path() / "test_yaml_config.yaml";
  std::ofstream file{path};
  file << "flag: true\n";
  file << "count: 3\n";
  file << "scale: 1.5\n";
  file << "name: \"camera\"\n";
  file << "path: \"/tmp/data\"\n";
  file << "names: [\"a\", \"b\"]\n";
  file << "cam0:\n";
  file << "  resolution: [752, 480]\n";
  file << "  intrinsic: [1.0, 2.0, 3.0, 4.0, 5.0]\n";
  file << "  extrinsic: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]\n";
  file << "vec2: [1.0, 2.0]\n";
  file << "vec3: [1.0, 2.0, 3.0]\n";
  file << "vec4: [1.0, 2.0, 3.0, 4.0]\n";
  file << "vec3i: [1, 2, 3]\n";
  file << "mat2:\n";
  file << "  rows: 2\n";
  file << "  cols: 2\n";
  file << "  data: [1.0, 2.0, 3.0, 4.0]\n";
  file << "matx:\n";
  file << "  rows: 2\n";
  file << "  cols: 3\n";
  file << "  data: [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]\n";
  file << "bad_matrix:\n";
  file << "  rows: 2\n";
  file << "  cols: 2\n";
  file << "  data: [1.0, 2.0, 3.0]\n";
  return path.string();
}

/** The loaded test config */
static YamlConfig load_config() {
  const auto config = YamlConfig::load(write_config());
  EXPECT_OK(config);
  return *config;
}

TEST(YamlConfig, load) {
  const auto config = YamlConfig::load(write_config());
  ASSERT_OK(config);
  ASSERT_EQ(config->file_path, write_config());

  // A missing file and a file that is not YAML
  ASSERT_NOT_OK(YamlConfig::load("/does/not/exist.yaml"));
  const fs::path bad = fs::temp_directory_path() / "test_bad_config.yaml";
  {
    std::ofstream file{bad};
    file << "key: [1, 2\n";
  }
  ASSERT_NOT_OK(YamlConfig::load(bad.string()));
  fs::remove(bad);
}

TEST(YamlConfig, has_key) {
  const auto config = load_config();
  ASSERT_EQ(yaml_has_key(config, "count"), 1);
  ASSERT_EQ(yaml_has_key(config, "cam0.resolution"), 1);
  ASSERT_EQ(yaml_has_key(config, "missing"), 0);
  ASSERT_EQ(yaml_has_key(config, "cam0.missing"), 0);
}

TEST(YamlConfig, parse_scalars) {
  const auto config = load_config();
  bool flag = false;
  int count = 0;
  double scale = 0.0;
  std::string name;
  fs::path path;
  ASSERT_OK(parse(config, "flag", flag));
  ASSERT_OK(parse(config, "count", count));
  ASSERT_OK(parse(config, "scale", scale));
  ASSERT_OK(parse(config, "name", name));
  ASSERT_OK(parse(config, "path", path));
  ASSERT_TRUE(flag);
  ASSERT_EQ(count, 3);
  ASSERT_DOUBLE_EQ(scale, 1.5);
  ASSERT_EQ(name, "camera");
  ASSERT_EQ(path, fs::path{"/tmp/data"});

  // A value that does not convert
  ASSERT_NOT_OK(parse(config, "name", count));
}

TEST(YamlConfig, parse_missing_key) {
  const auto config = load_config();

  // A missing key is an error, unless it is optional
  int value = 7;
  ASSERT_NOT_OK(parse(config, "missing", value));
  ASSERT_OK(parse(config, "missing", value, true));
  ASSERT_EQ(value, 7);

  Vec3 vec{1.0, 1.0, 1.0};
  ASSERT_NOT_OK(parse(config, "missing", vec));
  ASSERT_OK(parse(config, "missing", vec, true));
  ASSERT_NEAR((vec - Vec3{1.0, 1.0, 1.0}).norm(), 0.0, 1e-12);

  // The error names the key
  const Status status = parse(config, "cam0.missing", value);
  ASSERT_NE(status.error.find("cam0.missing"), std::string::npos);
}

TEST(YamlConfig, parse_std_vector) {
  const auto config = load_config();
  std::vector<std::string> names{"old"};
  ASSERT_OK(parse(config, "names", names));
  ASSERT_EQ(names, (std::vector<std::string>{"a", "b"}));
}

TEST(YamlConfig, parse_vectors) {
  const auto config = load_config();
  Vec2 vec2;
  Vec3 vec3;
  Vec4 vec4;
  Vec3i vec3i;
  Vec2i res;
  VecX intrinsic;
  Vec7 extrinsic;
  ASSERT_OK(parse(config, "vec2", vec2));
  ASSERT_OK(parse(config, "vec3", vec3));
  ASSERT_OK(parse(config, "vec4", vec4));
  ASSERT_OK(parse(config, "vec3i", vec3i));
  ASSERT_OK(parse(config, "cam0.resolution", res));
  ASSERT_OK(parse(config, "cam0.intrinsic", intrinsic));
  ASSERT_OK(parse(config, "cam0.extrinsic", extrinsic));
  ASSERT_NEAR((vec2 - Vec2{1.0, 2.0}).norm(), 0.0, 1e-12);
  ASSERT_NEAR((vec3 - Vec3{1.0, 2.0, 3.0}).norm(), 0.0, 1e-12);
  ASSERT_NEAR((vec4 - Vec4{1.0, 2.0, 3.0, 4.0}).norm(), 0.0, 1e-12);
  ASSERT_EQ(vec3i, (Vec3i{1, 2, 3}));
  ASSERT_EQ(res, (Vec2i{752, 480}));
  ASSERT_EQ(intrinsic.size(), 5);
  ASSERT_DOUBLE_EQ(intrinsic(4), 5.0);
  ASSERT_DOUBLE_EQ(extrinsic(6), 1.0);

  // A fixed size vector must have its number of values
  ASSERT_NOT_OK(parse(config, "vec2", vec3));
  ASSERT_NOT_OK(parse(config, "vec4", vec2));
  ASSERT_NOT_OK(parse(config, "count", vec2)); // Not a vector
}

TEST(YamlConfig, parse_matrices) {
  const auto config = load_config();
  Mat2 mat2;
  MatX matx;
  cv::Mat cv_mat;
  ASSERT_OK(parse(config, "mat2", mat2));
  ASSERT_OK(parse(config, "matx", matx));
  ASSERT_OK(parse(config, "matx", cv_mat));

  // Row major
  Mat2 expected;
  expected << 1.0, 2.0, 3.0, 4.0;
  ASSERT_NEAR((mat2 - expected).norm(), 0.0, 1e-12);
  ASSERT_EQ(matx.rows(), 2);
  ASSERT_EQ(matx.cols(), 3);
  ASSERT_DOUBLE_EQ(matx(1, 0), 4.0);
  ASSERT_EQ(cv_mat.rows, 2);
  ASSERT_EQ(cv_mat.cols, 3);
  ASSERT_DOUBLE_EQ(cv_mat.at<double>(1, 0), 4.0);

  // The size must match
  Mat3 mat3;
  ASSERT_NOT_OK(parse(config, "mat2", mat3));
  ASSERT_NOT_OK(parse(config, "bad_matrix", matx));
  ASSERT_NOT_OK(parse(config, "vec2", matx)); // No rows, cols and data
}

} // namespace cartesian
