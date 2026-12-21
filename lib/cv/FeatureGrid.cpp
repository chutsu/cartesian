#include "FeatureGrid.hpp"

#include <algorithm>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

namespace cartesian {

FeatureGrid::FeatureGrid(const int image_width,
                         const int image_height,
                         const int grid_rows,
                         const int grid_cols)
    : image_width{image_width},
      image_height{image_height}, grid_rows{grid_rows}, grid_cols{grid_cols},
      cells(grid_rows * grid_cols, 0) {
  assert(image_width > 0 && image_height > 0);
  assert(grid_rows > 0 && grid_cols > 0);
}

void FeatureGrid::add(const float pixel_x, const float pixel_y) {
  cells[cell_index(pixel_x, pixel_y)] += 1;
  keypoints.emplace_back(pixel_x, pixel_y);
}

int FeatureGrid::cell_index(const float pixel_x, const float pixel_y) const {
  // Clamp before converting to int, a pixel far outside of the image would
  // overflow it
  const int cell_w = (image_width + grid_cols - 1) / grid_cols;
  const int cell_h = (image_height + grid_rows - 1) / grid_rows;
  const float x = std::floor(pixel_x / cell_w);
  const float y = std::floor(pixel_y / cell_h);
  const int grid_x = std::clamp(x, 0.0f, float(grid_cols - 1));
  const int grid_y = std::clamp(y, 0.0f, float(grid_rows - 1));
  return grid_x + (grid_y * grid_cols);
}

int FeatureGrid::count(const int cell_idx) const {
  assert(cell_idx >= 0 && cell_idx < int(cells.size()));
  return cells[cell_idx];
}

void FeatureGrid::debug(const bool imshow) const {
  const int w = image_width;
  const int h = image_height;
  cv::Mat viz = cv::Mat::zeros(h, w, CV_8UC1);

  for (const auto &[x, y] : keypoints) {
    const cv::Point2f p(x, y);
    const int radius = 2;
    const cv::Scalar color{255, 255, 255};
    cv::circle(viz, p, radius, color, -1);
  }

  if (imshow) {
    cv::imshow("FeatureGrid", viz);
    cv::waitKey(0);
  }
}

} // namespace cartesian
