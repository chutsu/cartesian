#include "CalibTargetDetector.hpp"

#include <opencv2/imgproc.hpp>

#include "CalibTarget.hpp"

namespace cartesian {

CalibTargetDetector::CalibTargetDetector(const bool refine_corners)
    : refine_corners{refine_corners} {}

void CalibTargetDetector::set_refine_corners(const bool refine_corners) {
  this->refine_corners = refine_corners;
}

void CalibTargetDetector::refine_corners_subpix(const cv::Mat &image,
                                                std::vector<Vec2> &corners,
                                                const int half_window,
                                                const double max_shift) {
  refine_corners_subpix(image,
                        corners,
                        std::vector<int>(corners.size(), half_window),
                        max_shift);
}

void CalibTargetDetector::refine_corners_subpix(
    const cv::Mat &image,
    std::vector<Vec2> &corners,
    const std::vector<int> &half_windows,
    const double max_shift) {
  assert(image.channels() == 1);
  assert(corners.size() == half_windows.size());

  const int type = cv::TermCriteria::EPS + cv::TermCriteria::COUNT;
  const auto criteria = cv::TermCriteria{type, 30, 0.01};
  for (size_t i = 0; i < corners.size(); ++i) {
    // Skip corners with their search window not inside the image
    const int w = half_windows[i];
    const double margin = w + 2;
    const Vec2 &c = corners[i];
    const double x_max = image.cols - 1 - margin;
    const double y_max = image.rows - 1 - margin;
    const bool x_out = c.x() < margin || c.x() > x_max;
    const bool y_out = c.y() < margin || c.y() > y_max;
    if (w < 1 || x_out || y_out) {

      continue;
    }

    // Refine, and accept if it stayed close to where it started
    std::vector<cv::Point2f> point{cv::Point2f(c.x(), c.y())};
    cv::cornerSubPix(image, point, cv::Size{w, w}, cv::Size{-1, -1}, criteria);
    const Vec2 refined{point[0].x, point[0].y};
    if (refined.allFinite() && (refined - c).norm() <= max_shift) {
      corners[i] = refined;
    }
  }
}

} // namespace cartesian
