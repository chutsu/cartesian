#pragma once
#include <map>

#include "../../core/Core.hpp"
#include "../CalibTarget.hpp"

#include "CheckerboardConfig.hpp"

namespace cartesian {

// Forward declaration
struct Checkerboard;
using CheckerboardPtr = std::shared_ptr<Checkerboard>;

/** Checkerboard, the corners detected in an image of the board */
struct Checkerboard : CalibTarget {
  CheckerboardConfig config;

  /** Constructor, a checkerboard of `config` seen by `camera_id` at `ts` */
  Checkerboard(const timestamp_t &ts,
               const int camera_id,
               const CheckerboardConfig &config);

  /** Destructor */
  virtual ~Checkerboard() = default;

  /** Save the checkerboard to `save_path` */
  int save(const fs::path &save_path) const override;

  /** Load a checkerboard saved by `save`, fatal if it fails */
  static CheckerboardPtr load(const fs::path &data_path);

  /** Draw the detected corners on `image` */
  cv::Mat draw(const cv::Mat &image,
               const int marker_size = 2,
               const cv::Scalar &color = cv::Scalar{0, 0, 255}) const;
};

} // namespace cartesian
