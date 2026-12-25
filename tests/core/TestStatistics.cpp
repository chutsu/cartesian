#include <cmath>
#include <map>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "core/Statistics.hpp"
#include "core/Transform.hpp"

namespace cartesian {

TEST(Statistics, randf) {
  for (int i = 0; i < 100; i++) {
    const double x = randf(2.0, -1.0);
    ASSERT_GE(x, -1.0);
    ASSERT_LE(x, 2.0);
  }
}

TEST(Statistics, sum_mean_median_max) {
  const std::vector<double> x{3.0, 1.0, 4.0, 1.0, 5.0};
  ASSERT_DOUBLE_EQ(sum(x), 14.0);
  ASSERT_DOUBLE_EQ(mean(x), 2.8);
  ASSERT_DOUBLE_EQ(median(x), 3.0);
  ASSERT_DOUBLE_EQ(max(x), 5.0);

  // The median of an even number of values is the mean of the middle two
  ASSERT_DOUBLE_EQ(median(std::vector<double>{4.0, 1.0, 3.0, 2.0}), 2.5);
}

TEST(Statistics, var_and_stddev) {
  // The sample variance, divided by N - 1
  const std::vector<double> x{2.0, 4.0, 4.0, 4.0, 5.0, 5.0, 7.0, 9.0};
  ASSERT_NEAR(var(x), 32.0 / 7.0, 1e-12);
  ASSERT_NEAR(stddev(x), std::sqrt(32.0 / 7.0), 1e-12);
}

TEST(Statistics, vector_statistics) {
  const Vec3s v{Vec3{1.0, 2.0, 3.0}, Vec3{3.0, 2.0, 1.0}};
  ASSERT_NEAR((mean(v) - Vec3{2.0, 2.0, 2.0}).norm(), 0.0, 1e-12);
  ASSERT_NEAR((var(v) - Vec3{2.0, 0.0, 2.0}).norm(), 0.0, 1e-12);
  const Vec3 sd{std::sqrt(2.0), 0.0, std::sqrt(2.0)};
  ASSERT_NEAR((stddev(v) - sd).norm(), 0.0, 1e-12);
  const Vec3 e{std::sqrt(5.0), 2.0, std::sqrt(5.0)};
  ASSERT_NEAR((rmse(v) - e).norm(), 0.0, 1e-12);

  const Vec2s w{Vec2{1.0, -1.0}, Vec2{3.0, 1.0}};
  ASSERT_NEAR((mean(w) - Vec2{2.0, 0.0}).norm(), 0.0, 1e-12);
  ASSERT_NEAR((var(w) - Vec2{2.0, 2.0}).norm(), 0.0, 1e-12);
}

TEST(Statistics, rmse) {
  ASSERT_NEAR(rmse(std::vector<double>{3.0, -4.0}), std::sqrt(12.5), 1e-12);
}

TEST(Statistics, align_trajectory) {
  // The estimate is the ground truth in another frame
  const Mat4 T_GE = tf(euler321(Vec3{0.1, -0.2, 0.7}), Vec3{1.0, 2.0, 3.0});
  std::map<timestamp_t, Vec3> est;
  std::map<timestamp_t, Vec3> gnd;
  for (int k = 0; k < 20; k++) {
    const Vec3 p{std::cos(0.3 * k), std::sin(0.5 * k), 0.1 * k};
    est[k] = p;
    gnd[k] = tf_point(T_GE, p);
  }
  est[100] = Vec3{100.0, 0.0, 0.0}; // Not in the ground truth, ignored

  const Mat4 T = align_trajectory(est, gnd);
  ASSERT_NEAR((T - T_GE).norm(), 0.0, 1e-9);
  ASSERT_NEAR(trajectory_rmse(est, gnd), 0.0, 1e-9);
}

TEST(Statistics, mvn) {
  // The mean and standard deviation of the samples
  std::default_random_engine engine{42};
  const Vec3 mu{1.0, -2.0, 3.0};
  const Vec3 sd{0.5, 1.0, 2.0};
  Vec3s samples;
  for (int i = 0; i < 20000; i++) {
    samples.push_back(mvn(engine, mu, sd));
  }
  ASSERT_NEAR((mean(samples) - mu).norm(), 0.0, 0.05);
  ASSERT_NEAR((stddev(samples) - sd).norm(), 0.0, 0.05);
}

} // namespace cartesian
