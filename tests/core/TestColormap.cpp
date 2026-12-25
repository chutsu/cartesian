#include <functional>
#include <vector>

#include <gtest/gtest.h>

#include "core/Colormap.hpp"

namespace cartesian {

TEST(Colormap, in_range) {
  // Every colormap gives RGB values in [0, 255], also for t outside [0, 1]
  using Colormap = std::function<Vec3i(double)>;
  const std::vector<Colormap> colormaps{colormap::jet,
                                        colormap::gray,
                                        colormap::hot,
                                        colormap::cool,
                                        colormap::turbo,
                                        colormap::viridis,
                                        colormap::inferno,
                                        colormap::plasma};
  for (const auto &colormap : colormaps) {
    for (const double t : {-1.0, 0.0, 0.25, 0.5, 0.75, 1.0, 2.0}) {
      const Vec3i rgb = colormap(t);
      ASSERT_GE(rgb.minCoeff(), 0);
      ASSERT_LE(rgb.maxCoeff(), 255);
    }
  }
}

TEST(Colormap, gray) {
  ASSERT_EQ(colormap::gray(0.0), (Vec3i{0, 0, 0}));
  ASSERT_EQ(colormap::gray(1.0), (Vec3i{255, 255, 255}));
  ASSERT_EQ(colormap::gray(2.0), (Vec3i{255, 255, 255})); // Clamped
}

} // namespace cartesian
