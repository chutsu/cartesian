#pragma once

#include <map>
#include <set>
#include <utility>
#include <vector>

#include <ceres/ceres.h>

#include "../core/DataType.hpp"
#include "../ceres/SolverSummary.hpp"
#include "../core/StatusOr.hpp"
#include "../factors/CalibCameraFactor.hpp"
#include "../factors/LidarPlaneFactor.hpp"
#include "../lidar/LidarScan.hpp"

#include "CalibProblem.hpp"

namespace cartesian {

/**
 * Camera-LiDAR calibrator: the extrinsic T_C0L of each LiDAR, its pose in the
 * frame of camera 0, from views of planar targets. The cameras and the
 * targets are calibrated, and fixed.
 *
 * - A view is an interval of at least `still_duration` where the targets are
 *   still, its scans merged, or every image with its nearest scan if 0.
 * - The target is found in each scan around its pose from the cameras, and
 *   its planes give the initial guess of T_C0L, with RANSAC over the views.
 * - The guess is refined with the distances of the target points to their
 *   plane, and with a board (`add_board`), of its edge points to its edges.
 * - Optionally the noise of each sensor is estimated (`reweight`), the
 *   outliers removed (`outlier_threshold`), and the camera intrinsics refined
 *   (`estimate_intrinsics`).
 *
 * The uncertainty in `summary` assumes independent noise, it is optimistic:
 * check it by leaving views out, e.g. `exp_calib_camera_lidar --jackknife`.
 *
 * The config is the one of the camera calibration, with a `lidar<i>` per
 * LiDAR, and optionally the board of target i, [min_x, min_y, max_x, max_y]
 * [m] in the target frame:
 *
 *     lidar0:
 *       extrinsic: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
 *     board0: [-0.05, -0.05, 1.05, 0.85]
 *
 *     CalibCameraLidar calib;
 *     RETURN_IF_ERROR(calib.load("config.yaml"));
 *     RETURN_IF_ERROR(calib.solve());
 *     const Mat4 T_C0L = tf(calib.get_lidar_geometry(0)->extrinsic);
 *     const VecX sigma = calib.summary.get_sigma("lidar0"); // [dr, dalpha]
 */
struct CalibCameraLidar : CalibProblem {
  using Ptr = std::shared_ptr<CalibCameraLidar>; ///< Shared pointer

  using ViewSet = std::map<int, CalibTarget::Map>; ///< Targets by camera id
  using TargetPoints = std::map<timestamp_t, std::map<int, Vec3s>>; ///< By ts
  using Interval = std::pair<timestamp_t, timestamp_t>; ///< [start, end] [ns]

  // Settings
  // -- Views
  double still_duration = 0.5;     ///< Min time still of a view [s], or 0
  double still_rotation = 0.005;   ///< Max rotation in a view [rad]
  double still_translation = 0.01; ///< Max translation in a view [m]
  double max_time_diff = 0.05;     ///< Max time from a scan to its image [s]
  // -- Initial guess
  bool init_extrinsic = true; ///< Initial guess from the planes
  double init_margin = 0.5;   ///< Margin of the targets of the guess [m]
  double init_angle = 0.1;    ///< Max angle of a view of the guess [rad]
  double init_dist = 0.1;     ///< Max distance of a view of the guess [m]
  // -- Targets in the scans
  double target_margin = 0.1;    ///< Margin of the targets of the refine [m]
  double plane_threshold = 0.03; ///< Max distance to the plane [m]
  int max_view_points = 0;       ///< Max target points of a view, 0 all
  // -- Board edges
  double edge_sigma = 0.02;   ///< Noise of the edge points [m]
  double edge_bin = 0.02;     ///< Length of a bin of an edge [m]
  double max_edge_gap = 0.01; ///< Max gap of the edge points [m]
  // -- Noise
  double camera_sigma = 1.0; ///< Noise of the target points [px]
  double lidar_sigma = 0.01; ///< LiDAR range noise [m]
  // -- Noise estimation
  bool reweight = false;          ///< Estimate the noise of each sensor
  int max_reweights = 10;         ///< Max solves with the noise estimated
  double reweight_tol = 0.02;     ///< Relative change of the noise to stop
  double min_camera_sigma = 0.05; ///< Min noise estimated of a camera [px]
  double min_lidar_sigma = 0.001; ///< Min noise estimated of a LiDAR [m]
  // -- Outliers
  double huber_delta = 1.0;       ///< Huber loss of the LiDAR, in noise
  double outlier_threshold = 0.0; ///< Outliers beyond, in noise, 0 none
  // -- Solver
  int max_iters = 30;               ///< Max iterations of the solver
  bool estimate_intrinsics = false; ///< Refine the camera intrinsics

  // Boards and views
  std::map<int, std::pair<Vec2, Vec2>> boards;    ///< Board of each target
  std::map<timestamp_t, Interval> view_intervals; ///< Interval of each view
  std::map<int, std::set<std::pair<timestamp_t, int>>> lidar_views; ///< Used

  // Results: the summary of the solve, the uncertainty of the extrinsics, and
  // the noise estimated with `reweight` or `outlier_threshold`
  SolverSummary summary;
  std::map<int, double> camera_sigmas; ///< Noise of each camera [px]
  std::map<int, double> lidar_sigmas;  ///< Range noise of each LiDAR [m]
  std::map<int, double> edge_scales;   ///< Scale of the noise of the edges
  int num_outliers = 0;                ///< Residuals removed as outliers

  // Residuals
  ceres::LossFunctionWrapper loss{nullptr, ceres::TAKE_OWNERSHIP};
  std::map<const Factor *, ceres::ResidualBlockId> block_ids;
  std::map<timestamp_t, std::vector<CalibCameraFactor::Ptr>> camera_factors;
  std::map<int, std::vector<LidarPlaneFactor::Ptr>> lidar_factors;
  std::map<int, std::vector<LidarPlaneFactor::Ptr>> edge_factors;

  //////////////////////////////////////////////////////////////////////////////
  // VIEW METHODS                                                             //
  //////////////////////////////////////////////////////////////////////////////

  /** Load the config, see `CalibProblem::load`, and the boards */
  Status load(const std::string &config_path) override;

  /**
   * Add the board of the target `target_id`, for the edge residuals. The
   * board is the rectangle [`min_xy`, `max_xy`] [m] of the plane z = 0 of the
   * target frame, `min_xy` its bottom left corner and `max_xy` its top right
   * corner. They are relative to the target points: the origin of an
   * AprilGrid is the bottom left corner of tag 0, and the board is larger
   * than the grid by its border, for a border `b` all round:
   *
   *     calib.add_board(0, Vec2{-b, -b}, Vec2{width + b, height + b});
   *
   * where `width` and `height` are of the grid, from the outer corners of
   * its tags. Measure them on the board: an error of the board biases the
   * extrinsic along the board by about as much.
   */
  void add_board(const int target_id, const Vec2 &min_xy, const Vec2 &max_xy);

  /** Camera measurements by timestamp */
  std::map<timestamp_t, ViewSet> get_viewsets() const;

  /**
   * Pose T_C0T0 of target 0 of a view, from the target the most detected,
   * with PnP, an error if no target is detected enough
   */
  StatusOr<Mat4> estimate_view_pose(const ViewSet &viewset) const;

  /**
   * The intervals where the poses T_C0T0 of the targets stay within
   * `still_rotation` and `still_translation` of the first pose for at least
   * `still_duration`, by the timestamp in the middle, of the view
   */
  std::map<timestamp_t, Interval>
  find_still_views(const std::map<timestamp_t, Mat4> &view_poses) const;

  /** Add the view `ts` with its pose T_C0T0 and its camera measurements */
  void add_view(const timestamp_t ts,
                const Mat4 &T_C0T0,
                const ViewSet &viewset);

  /** The scan of `lidar_id` nearest to `ts`, null if none within the time */
  LidarScan::Ptr find_scan(const int lidar_id, const timestamp_t ts) const;

  /** The points of `lidar_id` measured in [start, end], null if none */
  LidarScan::Ptr merge_scans(const int lidar_id,
                             const timestamp_t start,
                             const timestamp_t end) const;

  /** The points of `lidar_id` of the view `ts`, of its interval */
  LidarScan::Ptr get_view_scan(const int lidar_id, const timestamp_t ts) const;

  /** Points of the targets in the views of `lidar_id` within `margin` */
  TargetPoints find_target_points(const int lidar_id, const double margin);

  //////////////////////////////////////////////////////////////////////////////
  // SOLVE                                                                    //
  //////////////////////////////////////////////////////////////////////////////

  /** Add the still views, or every image if `still_duration` is 0 */
  Status add_views();

  /** Use the view of `ts` and `target_id` for `lidar_id`, in `lidar_views` */
  bool use_view(const int lidar_id,
                const timestamp_t ts,
                const int target_id) const;

  /** Initial guess of the extrinsic of `lidar_id` from the target planes */
  Status initialize_lidar_extrinsic(const int lidar_id);

  /** Add the plane factors of the targets in the views of `lidar_id` */
  Status add_lidar_factors(const int lidar_id);

  /**
   * Add the edge factors of the boards in the views of `lidar_id`, of the
   * targets with a board and enough points, the number of factors added
   */
  int add_edge_factors(const int lidar_id);

  /**
   * Estimate the noise of each camera, and of the planes and the edges of
   * each LiDAR, from their residuals, and set it in their factors. The
   * largest relative change of the noise of a sensor
   */
  double reweight_factors();

  /**
   * Remove the outliers, the residuals beyond `outlier_threshold` times the
   * noise of their kind, robust, from the median of their absolute values,
   * per camera and per LiDAR for the planes and the edges. The number
   * removed
   */
  int remove_outliers();

  /**
   * Set the noise of each kind of residual from its inliers, their variance
   * corrected for the residuals beyond `outlier_threshold` cut off, and the
   * parameters fitted
   */
  void set_inlier_noise();

  /** Optimize for at most `max_iters` */
  SolverSummary optimize(const int max_iters);

  /**
   * Calibrate the LiDARs, and their uncertainty in `summary`, the covariance
   * of the extrinsic of LiDAR i, "lidar<i>", [dr, dalpha] [m, rad]. An error
   * if the views do not constrain them.
   * With `reweight` the summary is the one of the last solve
   */
  Status solve();
};

} // namespace cartesian
