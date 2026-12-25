#pragma once

#include "CalibProblem.hpp"

namespace cartesian {

/**
 * Camera-LiDAR calibrator, a placeholder, it has no methods yet.
 *
 *     CalibCameraLidar calib; // Nothing to calibrate yet
 */
struct CalibCameraLidar : CalibProblem {
  // Settings
  bool verbose = true;
  int max_iters = 100;
  int num_iters = 0;
  double final_cost = 0.0;

  virtual ~CalibCameraLidar() = default;
};

} // namespace cartesian
