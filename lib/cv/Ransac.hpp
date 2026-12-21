#pragma once
#include <vector>

#include <opencv2/core.hpp>

#include "../camera/CameraGeometry.hpp"

namespace cartesian {

class Ransac {
public:
  Ransac() = delete;

  /**
   * Perform RANSAC on keypoints `kps0` and `kps1` to reject outliers.
   */
  static void filter(const CameraGeometry &cam0_geom,
                     const CameraGeometry &cam1_geom,
                     const std::vector<cv::KeyPoint> &kps0,
                     const std::vector<cv::KeyPoint> &kps1,
                     std::vector<uchar> &inliers,
                     const double reproj_threshold = 0.5,
                     const double confidence = 0.99);

  /**
   * Convenience overload for the monocular case (same undistortion for both
   * images).
   */
  static void filter(const CameraGeometry &cam_geom,
                     const std::vector<cv::KeyPoint> &kps0,
                     const std::vector<cv::KeyPoint> &kps1,
                     std::vector<uchar> &inliers,
                     const double reproj_threshold = 0.75,
                     const double confidence = 0.99);
};

} // namespace cartesian
