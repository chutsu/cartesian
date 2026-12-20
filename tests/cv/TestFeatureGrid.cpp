#include <gtest/gtest.h>

#include "cv/FeatureGrid.hpp"

namespace cartesian {

TEST(FeatureGrid, test) {
  const int image_width = 640;
  const int image_height = 480;
  const int grid_rows = 3;
  const int grid_cols = 4;
  FeatureGrid grid{image_width, image_height, grid_rows, grid_cols};

  // One keypoint in the middle of each cell
  const float dx = (static_cast<double>(image_width) / grid_cols);
  const float dy = (static_cast<double>(image_height) / grid_rows);
  for (int i = 0; i < grid_rows; i++) {
    for (int j = 0; j < grid_cols; j++) {
      const float pixel_x = dx * j + dx / 2;
      const float pixel_y = dy * i + dy / 2;
      grid.add(pixel_x, pixel_y);
    }
  }

  for (int i = 0; i < grid_rows * grid_cols; i++) {
    ASSERT_EQ(grid.count(i), 1);
  }
  ASSERT_EQ(grid.keypoints.size(), size_t(grid_rows * grid_cols));
}

TEST(FeatureGrid, cell_borders) {
  // The cells are [k * cell_w, (k + 1) * cell_w), the same as the cells that
  // GridDetector detects in, also if the image size is not a multiple of the
  // grid size
  const std::vector<std::pair<int, int>> sizes = {{752, 480},
                                                  {640, 480},
                                                  {10, 7}};
  for (const auto &[w, h] : sizes) {
    const int rows = 3;
    const int cols = 4;
    const FeatureGrid grid{w, h, rows, cols};
    const int cell_w = std::ceil(float(w) / cols);
    const int cell_h = std::ceil(float(h) / rows);
    for (int y = 0; y < h; y++) {
      for (int x = 0; x < w; x++) {
        const int expected = (y / cell_h) * cols + (x / cell_w);
        ASSERT_EQ(grid.cell_index(x, y), expected) << x << ", " << y;
      }
    }
  }

  // On the borders
  const FeatureGrid grid{752, 480, 3, 4};
  ASSERT_EQ(grid.cell_index(187, 0), 0);
  ASSERT_EQ(grid.cell_index(188, 0), 1);
  ASSERT_EQ(grid.cell_index(0, 159), 0);
  ASSERT_EQ(grid.cell_index(0, 160), 4);

  // Subpixel, the border is at 188 and 160
  ASSERT_EQ(grid.cell_index(187.99f, 0.0f), 0);
  ASSERT_EQ(grid.cell_index(188.0f, 0.0f), 1);
  ASSERT_EQ(grid.cell_index(0.0f, 159.5f), 0);
  ASSERT_EQ(grid.cell_index(0.0f, 160.0f), 4);
}

TEST(FeatureGrid, outside_the_image) {
  // Keypoints outside of the image count in the nearest cell
  FeatureGrid grid{752, 480, 3, 4};
  grid.add(-5, -5);       // Top left
  grid.add(757, 10);      // Right of the top right
  grid.add(10, 485);      // Below the bottom left
  grid.add(752, 480);     // Bottom right corner
  grid.add(900, 900);     // Far from the bottom right
  grid.add(-0.5f, 1e30f); // Bottom left, does not overflow
  ASSERT_EQ(grid.count(0), 1);
  ASSERT_EQ(grid.count(3), 1);
  ASSERT_EQ(grid.count(8), 2);
  ASSERT_EQ(grid.count(11), 2);
}

} // namespace cartesian
