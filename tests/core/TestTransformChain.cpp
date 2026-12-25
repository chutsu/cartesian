#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "core/DataType.hpp"
#include "core/Transform.hpp"
#include "core/TransformChain.hpp"

namespace cartesian {

static Mat4 setup_transform(const Vec3 &euler, const Vec3 &r) {
  return tf(euler321(euler), r);
}

TEST(TransformChain, same_frame_is_identity) {
  TransformChain chain;
  chain.insert(0, 1, setup_transform(Vec3{0.1, 0.2, 0.3}, Vec3{1.0, 0.0, 0.0}));

  const auto found_00 = chain.find(0, 0);
  ASSERT_OK(found_00);
  ASSERT_TRUE((*found_00).isApprox(Mat4::Identity(), 1e-12));
}

TEST(TransformChain, direct_link_and_its_inverse) {
  TransformChain chain;
  const Mat4 T_01 = setup_transform(Vec3{0.1, -0.2, 0.3}, Vec3{1.0, 2.0, 3.0});
  chain.insert(0, 1, T_01);

  const auto found_01 = chain.find(0, 1);
  ASSERT_OK(found_01);
  ASSERT_TRUE((*found_01).isApprox(T_01, 1e-9));
  const auto found_10 = chain.find(1, 0);
  ASSERT_OK(found_10);
  ASSERT_TRUE((*found_10).isApprox(T_01.inverse(), 1e-9));
}

TEST(TransformChain, median_of_the_measurements_of_a_link) {
  TransformChain chain;
  chain.insert(0, 1, setup_transform(Vec3{0.0, 0.0, 0.0}, Vec3{1.0, 0.0, 0.0}));
  chain.insert(0, 1, setup_transform(Vec3{0.0, 0.0, 0.0}, Vec3{3.0, 0.0, 0.0}));

  const auto found_01 = chain.find(0, 1);
  ASSERT_OK(found_01);
  ASSERT_NEAR((*found_01)(0, 3), 2.0, 1e-9);
}

TEST(TransformChain, median_ignores_outliers) {
  const Mat4 T_01 = setup_transform(Vec3{0.1, -0.2, 0.3}, Vec3{1.0, 2.0, 3.0});
  const Vec3 rpy{1.0, 0.5, -1.0};
  const Mat4 outlier = setup_transform(rpy, Vec3{9.0, -4.0, 7.0});

  TransformChain chain;
  chain.insert(0, 1, T_01);
  chain.insert(0, 1, T_01);
  chain.insert(0, 1, outlier);

  const auto found_01 = chain.find(0, 1);
  ASSERT_OK(found_01);
  ASSERT_TRUE((*found_01).isApprox(T_01, 1e-9));
}

TEST(TransformChain, chains_the_links_between_frames) {
  // 0 -> 1 -> 2 -> 3, with 0 and 3 not linked
  const Mat4 T_01 = setup_transform(Vec3{0.1, -0.2, 0.3}, Vec3{1.0, 2.0, 3.0});
  const Mat4 T_12 = setup_transform(Vec3{-0.3, 0.1, 0.2}, Vec3{0.5, -1.0, 0.2});
  const Mat4 T_23 = setup_transform(Vec3{0.2, 0.3, -0.1}, Vec3{-1.0, 0.3, 0.7});
  TransformChain chain;
  chain.insert(0, 1, T_01);
  chain.insert(2, 1, T_12.inverse()); // Inserted the other way around
  chain.insert(2, 3, T_23);

  const auto found_02 = chain.find(0, 2);
  ASSERT_OK(found_02);
  ASSERT_TRUE((*found_02).isApprox(T_01 * T_12, 1e-9));
  const auto found_03 = chain.find(0, 3);
  ASSERT_OK(found_03);
  ASSERT_TRUE((*found_03).isApprox(T_01 * T_12 * T_23, 1e-9));
  const auto found_30 = chain.find(3, 0);
  ASSERT_OK(found_30);
  ASSERT_TRUE((*found_30).isApprox((T_01 * T_12 * T_23).inverse(), 1e-9));
}

TEST(TransformChain, unknown_and_disconnected_frames) {
  TransformChain chain;
  chain.insert(0, 1, Mat4::Identity());
  chain.insert(2, 3, Mat4::Identity());

  ASSERT_NOT_OK(chain.find(0, 9)); // Not in the chain
  ASSERT_NOT_OK(chain.find(9, 0)); // Not in the chain
  const Status status = get_status(chain.find(0, 3));
  ASSERT_NE(status.error.find("not connected"), std::string::npos);
}

} // namespace cartesian
