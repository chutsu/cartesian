#include <vector>

#include <gtest/gtest.h>

#include "core/Algebra.hpp"

namespace cartesian {

TEST(Algebra, sign) {
  ASSERT_EQ(sign(2.5), 1);
  ASSERT_EQ(sign(-0.3), -1);
  ASSERT_EQ(sign(0.0), 0);
  ASSERT_EQ(sign(1e-5), 0); // Within the tolerance of fltcmp
}

TEST(Algebra, fltcmp) {
  ASSERT_EQ(fltcmp(1.0, 1.0), 0);
  ASSERT_EQ(fltcmp(1.0, 1.00005), 0);
  ASSERT_EQ(fltcmp(1.1, 1.0), 1);
  ASSERT_EQ(fltcmp(1.0, 1.1), -1);
}

TEST(Algebra, binomial) {
  ASSERT_DOUBLE_EQ(binomial(5, 0), 1.0);
  ASSERT_DOUBLE_EQ(binomial(5, 5), 1.0);
  ASSERT_DOUBLE_EQ(binomial(5, 2), 10.0);
  ASSERT_DOUBLE_EQ(binomial(10, 3), 120.0);
}

TEST(Algebra, linspace) {
  ASSERT_TRUE(linspace(0.0, 1.0, 0).empty());

  const auto one = linspace(2.0, 5.0, 1);
  ASSERT_EQ(one.size(), 1);
  ASSERT_DOUBLE_EQ(one[0], 2.0);

  const auto x = linspace(0.0, 1.0, 5);
  const std::vector<double> expected{0.0, 0.25, 0.5, 0.75, 1.0};
  ASSERT_EQ(x.size(), expected.size());
  for (size_t i = 0; i < x.size(); i++) {
    ASSERT_DOUBLE_EQ(x[i], expected[i]);
  }
}

} // namespace cartesian
