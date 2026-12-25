#pragma once

#include <opencv2/features.hpp>

#include "FeatureGrid.hpp"

namespace cartesian {

/**
 * Grid detector
 *
 * Detects keypoints with `detector` in each cell of a `grid_rows` x `grid_cols`
 * grid over the image, so that the keypoints spread over the image. A cell
 * holds at most `max_keypoints / (grid_rows * grid_cols)` keypoints, the
 * keypoints of the previous frame count towards it.
 *
 *     GridDetector detector; // Or GridDetector{cv::ORB::create()}
 *     detector.max_keypoints = 200;
 *
 *     // The keypoints of the previous frame count in their cells
 *     std::vector<cv::KeyPoint> kps_new;
 *     detector.detect(image, kps_new, kps_prev);
 */
struct GridDetector {
  int max_keypoints = 100;
  int grid_rows = 3;
  int grid_cols = 4;
  double min_distance = 10; // Min distance [px] between the new keypoints

  /** Detector used in each cell, any detector that sets `KeyPoint::response` */
  cv::Ptr<cv::Feature2D> detector;

  /** Create a good-features-to-track detector, the default detector */
  static cv::Ptr<cv::Feature2D> gftt(const double quality_level = 0.01,
                                     const double min_distance = 10,
                                     const int block_size = 3,
                                     const bool use_harris = false,
                                     const double k = 0.04);

  /**
   * Constructor, `detector` is configured by the caller, the default is gftt
   */
  GridDetector(cv::Ptr<cv::Feature2D> detector = gftt());

  /**
   * Detect new keypoints `kps_new` in `image`, the best ones by response in
   * each cell that has room left after the keypoints `kps_prev`
   */
  void detect(
      const cv::Mat &image,
      std::vector<cv::KeyPoint> &kps_new,
      const std::vector<cv::KeyPoint> &kps_prev = std::vector<cv::KeyPoint>());

  /** Draw the grid, the keypoints and the number of keypoints in each cell */
  cv::Mat debug(const cv::Mat &image,
                const std::vector<cv::KeyPoint> &kps_new,
                const std::vector<cv::KeyPoint> &kps_prev) const;
};

} // namespace cartesian
