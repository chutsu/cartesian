#pragma once
#include <memory>

#include "../../core/DataType.hpp"
#include "../CalibTargetDetector.hpp"

#include "Checkerboard.hpp"

namespace cartesian {

/**
 * Checkerboard detector: detects the inner corners of a checkerboard in an
 * image.
 *
 *     CheckerboardDetector detector{config};
 *     const Checkerboard::Ptr board = detector.detect_board(ts, cam_id, image);
 *     if (board->detected()) {
 *       ...
 *     }
 */
struct CheckerboardDetector : CalibTargetDetector {
  CheckerboardConfig config;

  /**
   * `config.refine_corners` refines the corners with cv::cornerSubPix() after
   * the detection, in a window of 0.4 times the distance to the nearest
   * neighbouring corner. In simulation it halves the corner error (from 0.16 px
   * to 0.07 px).
   */
  CheckerboardDetector(const CheckerboardConfig &config);

  /** Detect the checkerboard, as a one element vector */
  std::vector<CalibTarget::Ptr> detect(const timestamp_t ts,
                                       const int camera_id,
                                       const cv::Mat &image) override;

  /**
   * Detect Checkerboard in a grayscale image. The checkerboard is returned
   * even if it was not found, check `detected()`.
   */
  Checkerboard::Ptr detect_board(const timestamp_t ts,
                                 const int camera_id,
                                 const cv::Mat &image) const;
};

} // namespace cartesian
