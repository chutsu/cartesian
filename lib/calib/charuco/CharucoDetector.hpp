#pragma once
#include <memory>

#include <opencv2/objdetect/charuco_detector.hpp>

#include "../../core/DataType.hpp"
#include "../CalibTargetDetector.hpp"

#include "Charuco.hpp"

namespace cartesian {

/**
 * ChArUco detector: detects the ArUco markers of a ChArUco board in an image,
 * and the corners of the squares between them.
 *
 *     CharucoDetector detector{config};
 *     const Charuco::Ptr board = detector.detect_board(ts, cam_id, image);
 *     if (board->detected()) {
 *       ...
 *     }
 */
struct CharucoDetector : CalibTargetDetector {
  CharucoConfig config;
  cv::aruco::CharucoBoard board;
  std::unique_ptr<cv::aruco::CharucoDetector> detector;

  /**
   * `config.refine_corners` refines the marker corners, and then the board
   * corners, to sub-pixel accuracy. In simulation it reduces the corner error
   * from 0.38 px to 0.25 px.
   */
  CharucoDetector(const CharucoConfig &config);

  /** Detect the board, as a one element vector */
  std::vector<CalibTarget::Ptr> detect(const timestamp_t ts,
                                       const int camera_id,
                                       const cv::Mat &image) override;

  /**
   * Detect ChArUco board in a grayscale image. The board is returned even if
   * it was not found, check `detected()`.
   */
  Charuco::Ptr detect_board(const timestamp_t ts,
                            const int camera_id,
                            const cv::Mat &image) const;
};

} // namespace cartesian
