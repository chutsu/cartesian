#pragma once
#include "../../core/DataType.hpp"
#include "../CalibTarget.hpp"

#include "CharucoConfig.hpp"

namespace cartesian {

/**
 * ChArUco board: the corners of the squares of a ChArUco board detected in an
 * image, identified by its ArUco markers, so that a part of the board is
 * enough.
 *
 *     CharucoDetector detector{config};
 *     const auto board = detector.detect_board(ts, camera_id, image);
 *     board->save("/tmp/charuco.csv");
 *     ASSIGN_OR_RETURN(const auto loaded, Charuco::load("/tmp/charuco.csv"));
 */
struct Charuco : CalibTarget {
  using Ptr = std::shared_ptr<Charuco>;

  CharucoConfig config;

  Charuco(const timestamp_t &ts,
          const int camera_id,
          const CharucoConfig &config);

  /** Save Charuco */
  int save(const fs::path &save_path) const override;

  /** Load Charuco */
  static StatusOr<Charuco::Ptr> load(const fs::path &data_path);

  /** Draw detected corners */
  cv::Mat draw(const cv::Mat &image,
               const int marker_size = 2,
               const cv::Scalar &color = cv::Scalar{0, 0, 255}) const;
};

} // namespace cartesian
