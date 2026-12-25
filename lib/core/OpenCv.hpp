#pragma once

/**
 * OpenCv: converting images and keypoints, and spreading, filtering and
 * tracking keypoints.
 *
 * Contents:
 *
 * - Images:
 *   - `gray2rgb`: Gray image to RGB
 *   - `rgb2gray`: RGB image to gray
 *   - `cvtype2str`: OpenCV type to a string, e.g. "8UC1"
 *
 * - Keypoints:
 *   - `kps2pts`: Keypoints to points
 *   - `print_keypoint`: Print a keypoint
 *   - `sort_keypoints`: Sort keypoints by response, strongest first
 *   - `spread_keypoints`: Keypoints at least a distance apart
 *
 * - Tracking:
 *   - `inlier_stats`: Number and ratio of inliers
 *   - `filter_outliers`: Remove the keypoints that are outliers
 *   - `optflow_track`: Track keypoints with optical flow
 *
 * Examples:
 *
 *     const cv::Mat gray = rgb2gray(image);
 *     cvtype2str(image.type());        // e.g. "8UC1"
 *
 *     // Keypoints at least `min_dist` pixels apart
 *     const auto kps = spread_keypoints(image, detected, 10);
 *
 *     // Track the keypoints of image i in image j
 *     std::vector<cv::KeyPoint> kps_j;
 *     std::vector<uchar> inliers;
 *     optflow_track(img_i, img_j, kps_i, kps_j, inliers);
 *     filter_outliers(kps_i, kps_j, inliers);
 */

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "DataType.hpp"

namespace cartesian {

/*******************************************************************************
 * IMAGES
 ******************************************************************************/

/**
 * Convert gray-scale image to rgb image
 * @param image
 * @returns RGB image
 */
cv::Mat gray2rgb(const cv::Mat &image);

/**
 * Convert rgb image to gray-scale image
 * @param image
 * @returns Gray-scale image
 */
cv::Mat rgb2gray(const cv::Mat &image);

/**
 * Convert cv::Mat type to string
 */
std::string cvtype2str(const int cvtype);

/*******************************************************************************
 * KEYPOINTS
 ******************************************************************************/

/**
 * Convert std::vector<cv::KeyPoint> to std::vector<cv::Point2f>
 */
std::vector<cv::Point2f> kps2pts(const std::vector<cv::KeyPoint> &kps);

/**
 * Print Keypoint
 */
void print_keypoint(const cv::KeyPoint &kp);

/**
 * Sort Keypoints
 */
void sort_keypoints(std::vector<cv::KeyPoint> &kps);

/**
 * Given a set of keypoints `kps` make sure they are atleast `min_dist` pixels
 * away from each other, if they are not remove them.
 */
std::vector<cv::KeyPoint> spread_keypoints(
    const cv::Mat &image,
    const std::vector<cv::KeyPoint> &kps,
    const int min_dist = 10,
    const std::vector<cv::KeyPoint> &kps_prev = std::vector<cv::KeyPoint>(),
    const bool debug = false);

/*******************************************************************************
 * TRACKING
 ******************************************************************************/

/**
 * Returns number of inliers, outliers and total from inlier vector.
 */
void inlier_stats(const std::vector<uchar> inliers,
                  size_t &num_inliers,
                  size_t &num_outliers,
                  size_t &num_total,
                  float &inlier_ratio);

/**
 * Filter Outliers
 */
void filter_outliers(std::vector<cv::KeyPoint> &kps_i,
                     std::vector<cv::KeyPoint> &kps_j,
                     const std::vector<uchar> &inliers);

/**
 * Track keypoints `pts_i` from image `img_i` to image `img_j` using optical
 * flow. Returns a tuple of `(pts_i, pts_j, inliers)` points in image i, j and a
 * vector of inliers.
 */
void optflow_track(const cv::Mat &img_i,
                   const cv::Mat &img_j,
                   const std::vector<cv::KeyPoint> &kps_i,
                   std::vector<cv::KeyPoint> &kps_j,
                   std::vector<uchar> &inliers,
                   const int patch_size = 50,
                   const int max_iter = 50,
                   const int max_level = 3,
                   const double epsilon = 0.001,
                   const bool debug = false);

// /**
//  * Perform RANSAC on keypoints `kps0` and `kps1` to reject outliers.
//  */
// void ransac(const std::vector<cv::KeyPoint> &kps0,
//             const std::vector<cv::KeyPoint> &kps1,
//             const undistort_func_t cam0_undist,
//             const undistort_func_t cam1_undist,
//             const double cam0_params[8],
//             const double cam1_params[8],
//             std::vector<uchar> &inliers,
//             const double reproj_threshold = 0.5,
//             const double confidence = 0.99);
//
// /**
//  * Perform RANSAC on keypoints `kps0` and `kps1` to reject outliers.
//  */
// void ransac(const std::vector<cv::KeyPoint> &kps0,
//             const std::vector<cv::KeyPoint> &kps1,
//             const undistort_func_t undist_func,
//             const double cam_params[8],
//             std::vector<uchar> &inliers,
//             const double reproj_threshold = 0.75,
//             const double confidence = 0.99);
//
// /**
//  * Check parallax
//  */
// void check_parallax(const camera_params_t &cam0_params,
//                     const camera_params_t &cam1_params,
//                     const extrinsic_t &cam0_ext,
//                     const extrinsic_t &cam1_ext,
//                     const std::vector<cv::KeyPoint> &kps0,
//                     const std::vector<cv::KeyPoint> &kps1,
//                     const double parallax_threshold,
//                     std::vector<uchar> &inliers);
//
// /**
//  * Filter features by triangulating them via a stereo-pair and see if the
//  * reprojection error is reasonable.
//  */
// void reproj_filter(const project_func_t cam_i_proj_func,
//                    const int cam_i_res[2],
//                    const double *cam_i_params,
//                    const double *cam_j_params,
//                    const double T_C0Ci[4 * 4],
//                    const double T_C0Cj[4 * 4],
//                    const std::vector<cv::KeyPoint> &kps_i,
//                    const std::vector<cv::KeyPoint> &kps_j,
//                    std::vector<cv::Point3d> &points,
//                    std::vector<bool> &inliers,
//                    const double reproj_threshold = 0.5);

} // namespace cartesian
