#pragma once

/**
 * CalibCameraLidarDirect: camera-LiDAR calibration without a target, the
 * extrinsic that aligns the intensities of the LiDAR points with the images
 * of the camera, as koide3's direct_visual_lidar_calibration.
 *
 * Contents:
 *
 * - Rendering:
 *   - `render_lidar`: Indices of the points visible from a camera, z-buffered
 *
 * - Similarity:
 *   - `rank_intensities`: Intensities as their ranks in [0, 1]
 *   - `nid`: Normalized information distance of paired values in [0, 1]
 *
 * - Calibration:
 *   - `DirectView`: Image of a camera and the points of a scan at the time
 *   - `CalibCameraLidarDirect`: Extrinsic of a LiDAR from views of a scene
 *
 * Examples:
 *
 *     // The points of a scan visible from the camera, at the extrinsic T_CL
 *     const auto visible = render_lidar(*camera, T_CL, scan.points);
 *
 *     // How well the LiDAR intensities and the image values predict each
 *     // other, 0 if exactly, 1 if not at all
 *     const double d = nid(lidar_values, image_values, 16);
 *
 *     CalibCameraLidarDirect calib;
 *     RETURN_IF_ERROR(calib.load("config.yaml"));
 *     RETURN_IF_ERROR(calib.solve());
 *     const Mat4 T_CL = tf(calib.extrinsic);
 */

#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "../camera/CameraGeometry.hpp"
#include "../core/DataType.hpp"
#include "../core/Status.hpp"
#include "../lidar/LidarScan.hpp"

namespace cartesian {

/*******************************************************************************
 * RENDERING
 ******************************************************************************/

/**
 * Indices of the `points` (LiDAR frame) visible from the camera at the
 * extrinsic `T_CL`: they project into the image, at least `min_depth` [m]
 * away, and within `depth_tol` (relative) of the nearest point of their cell
 * of `cell` x `cell` pixels, a z-buffer coarser than the image so that the
 * points of a sparse scan cover what is behind them
 */
std::vector<int> render_lidar(const CameraGeometry &camera,
                              const Mat4 &T_CL,
                              const std::vector<Vec3> &points,
                              const int cell = 8,
                              const double min_depth = 0.5,
                              const double depth_tol = 0.05);

/*******************************************************************************
 * SIMILARITY
 ******************************************************************************/

/** The `intensities` as their ranks, in [0, 1], an even histogram */
std::vector<double> rank_intensities(const std::vector<double> &intensities);

/**
 * Normalized information distance of the paired values `a` and `b` in
 * [0, 1], from their joint histogram of `bins` x `bins`, each value shared
 * by its 4 nearest bins with cubic B-spline weights, so that it is smooth:
 * 1 - I(a; b) / H(a, b), near 0 if one gives the other, 1 if they are
 * independent. It does not need the values to be alike, only to predict
 * each other, e.g. the reflectivity of a LiDAR and the brightness of an
 * image. With `db`, also its derivative w.r.t. each value of `b`.
 */
double nid(const std::vector<double> &a,
           const std::vector<double> &b,
           const int bins = 16,
           std::vector<double> *db = nullptr);

/*******************************************************************************
 * CALIBRATION
 ******************************************************************************/

/**
 * A view of a scene: the image of the camera, grayscale, values in [0, 1],
 * and the points of the LiDAR at the time, their intensities as ranks.
 *
 *     DirectView view;
 *     view.image = gray_float_image;
 *     view.points = scan.points;
 *     view.intensities = rank_intensities(scan.intensities);
 */
struct DirectView {
  cv::Mat image;                   ///< Grayscale image, CV_32F in [0, 1]
  std::vector<Vec3> points;        ///< Points p_L in the LiDAR frame [m]
  std::vector<double> intensities; ///< Intensity ranks of the points
};

/**
 * Camera-LiDAR calibrator without a target: the extrinsic T_CL of a LiDAR,
 * the pose of the LiDAR in the frame of the camera, that minimizes the
 * normalized information distance of the intensities of the LiDAR points and
 * the image values where they project, summed over the views. Each view is a
 * still scene, its scans merged into a dense cloud.
 *
 * The points visible are found with a z-buffer at the current extrinsic,
 * the extrinsic refined with L-BFGS on the gradient of the NID, or
 * Nelder-Mead, over its 6 degrees of freedom, and
 * again, at each of the blurs of the images, coarse to fine, until a round
 * barely improves the NID or moves the extrinsic, the views evaluated in
 * parallel with OpenMP. It needs a guess within a few degrees and
 * centimeters, and a scene with texture in both sensors, or with
 * `init_search` a guess of the translation, the rotation searched.
 *
 *     CalibCameraLidarDirect calib;
 *     RETURN_IF_ERROR(calib.add_camera("BrownConrady5", res, intrinsic));
 *     calib.extrinsic = tf_vec(T_CL_guess);
 *     calib.add_view(image, scan);
 *     RETURN_IF_ERROR(calib.solve());
 *
 * Or from a config, the camera `cam0`, the guess `lidar0.extrinsic`, and the
 * views in `<data_path>/cam0/data/<ts>.png` and `lidar0/data/<ts>.pcd`, the
 * scan of a view the one nearest the image.
 */
struct CalibCameraLidarDirect {
  using Ptr = std::shared_ptr<CalibCameraLidarDirect>; ///< Shared pointer

  // Settings
  // -- Rendering
  int cell = 8;            ///< Pixels of a cell of the z-buffer
  double min_depth = 0.5;  ///< Min depth of a point [m]
  double depth_tol = 0.05; ///< Relative depth behind the nearest, visible
  int max_points = 300000; ///< Max points of a view, every k-th

  // -- Optimization
  int nid_bins = 16;                        ///< Bins of the NID histograms
  std::vector<double> blurs{4.0, 2.0, 1.0}; ///< Blur of the stages [px]
  int max_rounds = 8;                       ///< Renders of a stage
  int max_evals = 600;                      ///< Cost evaluations of a round
  double step_translation = 0.02;           ///< First step of the search [m]
  double step_rotation = 0.01;              ///< First step of the search [rad]
  double nid_tol = 1e-5;                    ///< Min NID improvement of a round
  double min_translation = 5e-4;            ///< Min move of a round [m]
  double min_rotation = 1.7e-4;             ///< Min move of a round [rad]
  bool use_gradient = true;                 ///< L-BFGS, or Nelder-Mead

  // -- Initial guess
  bool init_search = false;  ///< Search the rotation of the guess first
  double search_blur = 8.0;  ///< Blur of the search [px]
  double search_range = 0.1; ///< Range of the grid about the best axes [rad]
  double search_step = 0.05; ///< Step of the grid [rad]
  bool verbose = false;      ///< Print the progress

  // Camera, LiDAR and views
  CameraGeometry::Ptr camera;    ///< The camera
  Vec7 extrinsic = tf_vec();     ///< T_CL, the guess, then the result
  std::vector<DirectView> views; ///< The views

  // Results
  double initial_nid = 0.0; ///< Mean NID of the views at the guess, no blur
  double final_nid = 0.0;   ///< Mean NID of the views at the result, no blur

  /** Load the camera, the guess and the views of a config, see above */
  Status load(const std::string &config_path);

  /** Add the camera, an error if there is no such model */
  Status add_camera(const std::string &model,
                    const Vec2i &resolution,
                    const VecX &intrinsic);

  /** Add a view, an image (grayscale or color) and the scan at the time */
  void add_view(const cv::Mat &image, const LidarScan &scan);

  /**
   * Mean NID of the views at the extrinsic `T_CL`, of the points `visible`
   * of each view, on the `images`, the images of the views blurred. With
   * `grad`, also its gradient w.r.t. the extrinsic, [dr, dalpha], r + dr and
   * C * exp(dalpha)
   */
  double cost(const Vec7 &T_CL,
              const std::vector<std::vector<int>> &visible,
              const std::vector<cv::Mat> &images,
              Vec6 *grad = nullptr) const;

  /**
   * Search the rotation of the extrinsic, its translation kept: the 24
   * rotations of the axes of the LiDAR onto the axes of the camera, then a
   * grid of `search_range` in steps of `search_step` about each axis around
   * the best, the one of the least NID, the images blurred by `search_blur`.
   * For a guess of the translation only, e.g. 0, a LiDAR near the camera
   */
  Status search_rotation();

  /** Calibrate, the rotation searched first with `init_search` */
  Status solve();
};

} // namespace cartesian
