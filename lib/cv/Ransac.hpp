#pragma once
#include <vector>

#include <opencv2/core.hpp>

#include "../camera/CameraGeometry.hpp"

namespace cartesian {

/**
 * RANSAC rejection of the outlier matches of keypoints between two images, with
 * the epipolar constraint of the undistorted keypoints. The matches are of the
 * same camera at two times, or of two cameras of a stereo pair.
 *
 *     std::vector<uchar> inliers;
 *     Ransac::filter(camera, kps_km1, kps_k, inliers);
 *     filter_outliers(kps_km1, kps_k, inliers); // See OpenCv.hpp
 */
struct Ransac {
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
