#include "GridDetector.hpp"

namespace cartesian {

cv::Ptr<cv::Feature2D> GridDetector::gftt(const double quality_level,
                                          const double min_distance,
                                          const int block_size,
                                          const bool use_harris,
                                          const double k) {
  const int max_features = 1000;
  return cv::GFTTDetector::create(max_features,
                                  quality_level,
                                  min_distance,
                                  block_size,
                                  use_harris,
                                  k);
}

GridDetector::GridDetector(cv::Ptr<cv::Feature2D> detector)
    : detector{detector} {}

void GridDetector::detect(const cv::Mat &image,
                          std::vector<cv::KeyPoint> &kps_new,
                          const std::vector<cv::KeyPoint> &kps_prev) {
  // Asserts
  assert(image.channels() == 1);
  assert(!detector.empty());

  // The new keypoints are the output, spread_keypoints() below would filter
  // anything that is already in there
  kps_new.clear();

  // Calculate number of grid cells and max corners per cell
  const int img_w = image.size().width;
  const int img_h = image.size().height;
  const int dx = int(std::ceil(float(img_w) / float(grid_cols)));
  const int dy = int(std::ceil(float(img_h) / float(grid_rows)));
  const int num_cells = grid_rows * grid_cols;
  const int max_per_cell = floor(max_keypoints / num_cells);

  // Create feature grid of previous keypoints
  FeatureGrid grid{img_w, img_h, grid_rows, grid_cols};
  for (const auto &kp : kps_prev) {
    const int pixel_x = kp.pt.x;
    const int pixel_y = kp.pt.y;
    grid.add(pixel_x, pixel_y);
  }

  // Detect keypoints in each grid cell. The detector only sees the cell, a
  // mask would make it process the whole image for every cell
  for (int row = 0; row < grid_rows; row++) {
    for (int col = 0; col < grid_cols; col++) {
      const int x = col * dx;
      const int y = row * dy;
      const int cell_idx = row * grid_cols + col;
      if (x >= img_w || y >= img_h) {
        continue;
      }

      // How many more keypoints fit in the cell
      const int vacancy = max_per_cell - grid.count(cell_idx);
      if (vacancy <= 0) {
        continue;
      }

      // Detect keypoints in the cell
      const int w = std::min(dx, img_w - x);
      const int h = std::min(dy, img_h - y);
      const cv::Rect roi(x, y, w, h);
      std::vector<cv::KeyPoint> kps_cell;
      detector->detect(image(roi), kps_cell);

      // Keep the best ones, by response. Detectors that return the keypoints
      // ordered, without a response, keep their order
      std::stable_sort(kps_cell.begin(),
                       kps_cell.end(),
                       [](const cv::KeyPoint &a, const cv::KeyPoint &b) {
                         return a.response > b.response;
                       });
      for (int i = 0; i < std::min((int) kps_cell.size(), vacancy); i++) {
        auto kp = kps_cell[i];
        kp.pt.x += x;
        kp.pt.y += y;
        kps_new.push_back(kp);
        grid.add(kp.pt.x, kp.pt.y);
      }
    }
  }
  kps_new = spread_keypoints(image, kps_new, min_distance, kps_prev);
}

cv::Mat GridDetector::debug(const cv::Mat &image,
                            const std::vector<cv::KeyPoint> &kps_new,
                            const std::vector<cv::KeyPoint> &kps_prev) const {
  // Form feature grid
  const int img_w = image.size().width;
  const int img_h = image.size().height;
  FeatureGrid grid{img_w, img_h, grid_rows, grid_cols};
  for (const auto &kp : kps_prev) {
    const int pixel_x = kp.pt.x;
    const int pixel_y = kp.pt.y;
    grid.add(pixel_x, pixel_y);
  }

  // Visualization properties
  const auto red = cv::Scalar{0, 0, 255};
  const auto yellow = cv::Scalar{0, 255, 255};
  const auto line = cv::LINE_AA;
  const auto font = cv::FONT_HERSHEY_SIMPLEX;

  // Setup
  const int dx = int(std::ceil(float(img_w) / float(grid_cols)));
  const int dy = int(std::ceil(float(img_h) / float(grid_rows)));
  cv::Mat viz;
  cv::cvtColor(image, viz, cv::COLOR_GRAY2RGB);

  // Draw vertical lines
  for (int col = 0; col < grid_cols; col++) {
    const int x = col * dx;
    cv::line(viz, cv::Point2f(x, 0), cv::Point2f(x, img_h), red, 1, line);
  }

  // Draw horizontal lines
  for (int row = 0; row < grid_rows; row++) {
    const int y = row * dy;
    cv::line(viz, cv::Point2f(0, y), cv::Point2f(img_w, y), red, 1, line);
  }

  // Draw bin numbers
  for (int row = 0; row < grid_rows; row++) {
    for (int col = 0; col < grid_cols; col++) {
      const auto text = std::to_string(grid.count(row * grid_cols + col));
      const auto origin = cv::Point2f{col * dx + 10.0f, row * dy + 20.0f};
      cv::putText(viz, text, origin, font, 0.5, red, 1, line);
    }
  }

  // Draw keypoints
  cv::drawKeypoints(viz, kps_new, viz, red);
  cv::drawKeypoints(viz, kps_prev, viz, yellow);

  return viz;
}

} // namespace cartesian
