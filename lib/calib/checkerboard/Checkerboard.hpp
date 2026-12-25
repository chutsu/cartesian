#pragma once
#include <map>

#include "../../core/DataType.hpp"
#include "../CalibTarget.hpp"

#include "CheckerboardConfig.hpp"

namespace cartesian {

/**
 * Checkerboard, the corners detected in an image of the board
 *
 *     CheckerboardDetector detector{config};
 *     const auto board = detector.detect_board(ts, camera_id, image);
 *     board->save("/tmp/board.csv");
 *     ASSIGN_OR_RETURN(const auto copy, Checkerboard::load("/tmp/board.csv"));
 */
struct Checkerboard : CalibTarget {
  using Ptr = std::shared_ptr<Checkerboard>;

  CheckerboardConfig config;

  /** Constructor, a checkerboard of `config` seen by `camera_id` at `ts` */
  Checkerboard(const timestamp_t &ts,
               const int camera_id,
               const CheckerboardConfig &config);

  /** Save the checkerboard to `save_path` */
  int save(const fs::path &save_path) const override;

  /** Load a checkerboard saved by `save`, fatal if it fails */
  static StatusOr<Checkerboard::Ptr> load(const fs::path &data_path);

  /** Draw the detected corners on `image` */
  cv::Mat draw(const cv::Mat &image,
               const int marker_size = 2,
               const cv::Scalar &color = cv::Scalar{0, 0, 255}) const;
};

} // namespace cartesian
