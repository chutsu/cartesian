#pragma once

#include <deque>

#include "../ceres/PoseManifold.hpp"
#include "../core/DataType.hpp"
#include "../factors/CalibCameraFactor.hpp"

#include "CalibProblem.hpp"
#include "SolvePnp.hpp"

namespace cartesian {

/**
 * Camera Calibrator
 *
 * `solve()` calibrates with all the views at once. With `window_size` set, it
 * adds the views one by one instead, only keeps the most recent `window_size`
 * views in the problem, and optimizes after each new view (a sliding window).
 * The views that leave the window are dropped, not marginalized, so the
 * calibration is estimated from the last `window_size` views.
 *
 *     CalibCamera calib;
 *     RETURN_IF_ERROR(calib.load("calib_camera.yaml"));
 *     RETURN_IF_ERROR(calib.solve());
 *     calib.print_summary(stdout);
 */
struct CalibCamera : CalibProblem {
  using ViewSet = std::map<int, CalibTarget::Map>; ///< Targets by camera id
  using CameraResiduals = std::map<int, std::vector<CalibCameraFactor::Ptr>>;

  // Settings
  int window_size = 0;       // Number of views kept in the problem, 0 for all
  int window_max_iters = 10; // Max iterations of the optimization / view

  // Residuals
  std::deque<timestamp_t> view_timestamps; // Views in the problem, oldest first
  std::map<timestamp_t, CameraResiduals> resblocks;
  std::map<timestamp_t, std::vector<ceres::ResidualBlockId>> resblock_ids;

  /** Constructors */
  CalibCamera() = default;

  /** Add camera calibration view */
  void add_view(const ViewSet &measurements);

  /** Remove the view at `ts`, its pose and residual blocks, from the problem */
  void remove_view(const timestamp_t ts);

  /** Optimize the problem for at most `max_iters` iterations */
  ceres::Solver::Summary optimize(const int max_iters);

  /** Solve, an error if there are no cameras, targets or camera data */
  Status solve();
};

} // namespace cartesian
