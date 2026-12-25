#pragma once

#include <assert.h>
#include <cmath>
#include <utility>
#include <vector>

namespace cartesian {

/**
 * Feature Grid
 *
 * The idea is to take all the feature positions and put them into grid cells
 * across the full image space. This is so that one could keep track of how
 * many feautures are being tracked in each individual grid cell and act
 * accordingly. The cells are numbered row by row, for a 3 x 4 grid:
 *
 * o-----> x
 * | ---------------------
 * | |  0 |  1 |  2 |  3 |
 * V ---------------------
 * y |  4 |  5 |  6 |  7 |
 *   ---------------------
 *   |  8 |  9 | 10 | 11 |
 *   ---------------------
 *
 *   cell_w = ceil(img_w / grid_cols)
 *   cell_h = ceil(img_h / grid_rows)
 *   grid_x = clamp(floor(pixel_x / cell_w), 0, grid_cols - 1)
 *   grid_y = clamp(floor(pixel_y / cell_h), 0, grid_rows - 1)
 *   cell_idx = grid_x + (grid_y * grid_cols)
 *
 * The pixel coordinates are subpixel, like cv::KeyPoint. The cells are the
 * same as the ones GridDetector detects in, [k * cell_w, (k + 1) * cell_w), a
 * keypoint outside of the image counts in the nearest cell.
 *
 *     FeatureGrid grid{image.cols, image.rows}; // 3 x 4 cells by default
 *     for (const auto &kp : kps) {
 *       grid.add(kp.pt.x, kp.pt.y);
 *     }
 *     const int n = grid.count(grid.cell_index(x, y));
 */
struct FeatureGrid {
  int image_width;
  int image_height;
  int grid_rows;
  int grid_cols;
  std::vector<int> cells;
  std::vector<std::pair<float, float>> keypoints;

  FeatureGrid(const int image_width,
              const int image_height,
              const int grid_rows = 3,
              const int grid_cols = 4);

  /** Add keypoint, it counts in the nearest cell if it is outside the image */
  void add(const float pixel_x, const float pixel_y);

  /** Return the index of the cell that the pixel is in */
  int cell_index(const float pixel_x, const float pixel_y) const;

  /** Return cell count */
  int count(const int cell_idx) const;

  /** Debug */
  void debug(const bool imshow = true) const;
};

} // namespace cartesian
