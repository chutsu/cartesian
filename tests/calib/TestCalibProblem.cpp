#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "calib/CalibProblem.hpp"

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

} // namespace cartesian
