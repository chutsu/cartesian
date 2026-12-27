#pragma once

/**
 * CalibCameraLidar: camera-LiDAR calibration without a target, the
 * extrinsic from features matched between the LiDAR and the images, then
 * aligning the edges of the LiDAR points with the edges of the images.
 *
 * Contents:
 *
 * - Rendering:
 *   - `render_lidar`: Indices of the points visible from a camera, z-buffered
 *
 * - Intensities:
 *   - `rank_intensities`: Intensities as their ranks in [0, 1]
 *
 * - Feature matching:
 *   - `render_lidar_image`: Intensity image of the points seen by a camera
 *   - `shade_lidar_image`: Shaded image of the surfaces of a rendering
 *   - `extrinsic_from_matches`: Extrinsic from points matched to pixels, PnP
 *
 * - Edges:
 *   - `lidar_edge_points`: Points on depth and intensity edges of a view
 *   - `edge_distance_image`: Distance of each pixel to the nearest image edge
 *
 * - Calibration:
 *   - `DirectView`: Image of a camera and the points of a scan at the time
 *   - `CalibCameraLidar`: Extrinsic of a LiDAR from views of a scene
 *
 * Examples:
 *
 *     // The points of a scan visible from the camera, at the extrinsic T_CL
 *     const auto visible = render_lidar(*camera, T_CL, scan.points);
 *
 *     // The intensities of a scan as their ranks, an even histogram
 *     const auto ranks = rank_intensities(scan.intensities);
 *
 *     // The LiDAR as a camera at T_CL would see it, at half the resolution,
 *     // and the index of the point of each pixel, -1 without one
 *     cv::Mat image, index;
 *     render_lidar_image(*camera, T_CL, pts, ranks, 0.5, 4, image, index);
 *     const cv::Mat shaded = shade_lidar_image(T_CL, pts, index);
 *
 *     // T_CL from the points p_L matched to the pixels z, PnP with RANSAC
 *     const auto T = extrinsic_from_matches(*camera, p_L, z, 8.0, 30);
 *
 *     // The points on edges, and the distance of the pixels to image edges
 *     const auto edges = lidar_edge_points(*camera, T_CL, pts, ranks, 0.5);
 *     const cv::Mat dist = edge_distance_image(gray, 2.0);
 *
 *     // Features + edges
 *     CalibCameraLidar calib;
 *     RETURN_IF_ERROR(calib.load("config.yaml"));
 *     calib.aliked_model = "aliked-n16rot-top1k-640.onnx";
 *     calib.lightglue_model = "aliked_lightglue.onnx";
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
#include "../core/StatusOr.hpp"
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
 * INTENSITIES
 ******************************************************************************/

/** The `intensities` as their ranks, in [0, 1], an even histogram */
std::vector<double> rank_intensities(const std::vector<double> &intensities);

/*******************************************************************************
 * FEATURE MATCHING
 ******************************************************************************/

/**
 * The intensity image of the `points` (LiDAR frame) seen by the camera at the
 * extrinsic `T_CL`, its resolution scaled by `scale`: `image` the
 * `intensities` in [0, 1] of the nearest point of each pixel, CV_8U, and
 * `index` the index of the point of each pixel, CV_32S, -1 without one. The
 * points are the ones `render_lidar` finds visible, with its defaults, the
 * points behind others hidden even where the others are sparse. The holes
 * between the points are filled from their nearest neighbours, up to `fill`
 * pixels away. With dense points, the image looks like the camera's, for
 * matching features.
 */
void render_lidar_image(const CameraGeometry &camera,
                        const Mat4 &T_CL,
                        const std::vector<Vec3> &points,
                        const std::vector<double> &intensities,
                        const double scale,
                        const int fill,
                        cv::Mat &image,
                        cv::Mat &index);

/**
 * A shaded image of the surfaces of the rendering `index` of the `points`
 * (LiDAR frame) at the extrinsic `T_CL`, of `render_lidar_image`, CV_8U: the
 * cosine of the angle between the normal of the surface at a pixel, from the
 * points `step` pixels away on either side, and the ray of the pixel, 0
 * where there is no surface. It shows the shape of the scene whatever its
 * reflectivity, for matching to the images where the intensities do not.
 */
cv::Mat shade_lidar_image(const Mat4 &T_CL,
                          const std::vector<Vec3> &points,
                          const cv::Mat &index,
                          const int step = 3);

/**
 * The extrinsic T_CL from the LiDAR points `p_L` matched to the pixels `z` of
 * the camera: PnP with RANSAC on the rays of the pixels, a match an inlier
 * within `threshold` [px], refined on the inliers, the indices of the
 * matches in `inliers`. NOT_FOUND if fewer than `min_inliers`.
 */
StatusOr<Mat4> extrinsic_from_matches(const CameraGeometry &camera,
                                      const std::vector<Vec3> &p_L,
                                      const std::vector<Vec2> &z,
                                      const double threshold,
                                      const int min_inliers,
                                      std::vector<int> *inliers = nullptr);

/*******************************************************************************
 * EDGES
 ******************************************************************************/

/**
 * Indices of the `points` on edges, seen by the camera at the extrinsic
 * `T_CL`, rendered as `render_lidar_image` does at `scale`: the nearer point
 * of a pixel whose depth is more than `depth_jump` (relative) nearer than a
 * neighbour's, an occluding edge, and the point of a pixel on a Canny edge of
 * the intensity image. Edges of the geometry show in the camera image
 * whatever the intensities, for aligning them across the sensors.
 */
std::vector<int> lidar_edge_points(const CameraGeometry &camera,
                                   const Mat4 &T_CL,
                                   const std::vector<Vec3> &points,
                                   const std::vector<double> &intensities,
                                   const double scale,
                                   const double depth_jump = 0.1);

/**
 * Distance [px] of each pixel of the grayscale `image`, CV_32F in [0, 1], to
 * the nearest Canny edge of the image blurred by `blur` [px], CV_32F, at
 * most `max_distance`. The thresholds of Canny are from Otsu's threshold.
 */
cv::Mat edge_distance_image(const cv::Mat &image,
                            const double blur,
                            const double max_distance = 30.0);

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
 * the pose of the LiDAR in the frame of the camera, from views of still
 * scenes, each an image and its scans merged into a dense cloud. It runs in
 * two steps, an initial guess of `init`, then the refinement on the edges,
 * and `method()` names them, "features + edges" by default.
 *
 * Initial guess (`initial_guess`):
 *
 * - `FEATURES`, the default: matched features, as koide3's
 *   (`match_features`): the LiDAR of each view rendered as an image from the
 *   guess (`render_lidar_image`), its features matched to the camera image's
 *   with ALIKED and LightGlue, OpenCV's ONNX models `aliked_model` and
 *   `lightglue_model`, and the extrinsic solved from the matches of all the
 *   views with PnP (`extrinsic_from_matches`). With `search_axes`, also from
 *   the 24 rotations of the axes, the one with the most inliers kept. The
 *   LiDAR is then rendered again at the result and matched again, up to
 *   `rematch_iters` times while that gains inliers. With `match_shading`, a
 *   shaded image of the geometry of each view (`shade_lidar_image`) is
 *   matched too. A result farther than `max_translation` from the camera is
 *   rejected. It needs the rotation of the guess within about 15 degrees,
 *   the translation is solved.
 * - `GUESS`: `extrinsic` as it is, within a few degrees and centimeters.
 *
 * Refinement (`refine_edges`), at each of `blurs` of the images, coarse to
 * fine: non-linear least squares of the distance of the LiDAR edge points,
 * occluding edges and intensity edges, to the edges of the images where they
 * project (`lidar_edge_points`, `edge_distance_image`), with a Cauchy loss,
 * solved with Ceres. Also the `covariance` of the result, from Ceres or a
 * block bootstrap of `bootstrap` refits.
 *
 *     CalibCameraLidar calib;
 *     RETURN_IF_ERROR(calib.add_camera("BrownConrady5", res, intrinsic));
 *     calib.extrinsic = tf_vec(T_CL_guess);
 *     calib.add_view(image, scan);
 *     calib.aliked_model = "aliked-n16rot-top1k-640.onnx";
 *     calib.lightglue_model = "aliked_lightglue.onnx";
 *     RETURN_IF_ERROR(calib.solve()); // Features + edges
 *
 *     // Edges from the guess, within a few degrees and centimeters
 *     calib.init = CalibCameraLidar::Init::GUESS;
 *     RETURN_IF_ERROR(calib.solve());
 *
 * Or from a config, the camera `cam0`, the guess `lidar0.extrinsic`, and the
 * views in `<data_path>/cam0/data/<ts>.png` and `lidar0/data/<ts>.pcd`, the
 * scan of a view the one nearest the image.
 */
struct CalibCameraLidar {
  using Ptr = std::shared_ptr<CalibCameraLidar>; ///< Shared pointer

  //////////////////////////////////////////////////////////////////////////////
  // SETTINGS                                                                 //
  //////////////////////////////////////////////////////////////////////////////

  /** The initial guess, see `initial_guess` */
  enum class Init {
    FEATURES, ///< Of the PnP of matched features, `match_features`
    GUESS,    ///< The guess of `extrinsic` as it is
  };

  // -- Method
  bool verbose = false;       ///< Print the progress
  Init init = Init::FEATURES; ///< The initial guess

  // -- Initial guess: features
  std::string aliked_model;     ///< ALIKED ONNX model, e.g. top1k-640
  std::string lightglue_model;  ///< LightGlue ONNX model for ALIKED
  bool search_axes = false;     ///< Also from the 24 rotations of the axes
  int feature_size = 640;       ///< Input size of ALIKED, square [px]
  double feature_scale = 0.5;   ///< Scale of the LiDAR images
  int feature_fill = 4;         ///< Max hole filled in the LiDAR images [px]
  double min_coverage = 0.2;    ///< Min of a LiDAR image covered, to match
  bool match_shading = false;   ///< Also match a shaded image of the geometry
  double pnp_threshold = 8.0;   ///< Max reprojection error of an inlier [px]
  int min_inliers = 30;         ///< Min inliers of the PnP
  int rematch_iters = 0;        ///< Renders at the PnP result, matched again
  double max_translation = 1.0; ///< Max |r| of a PnP result [m], 0 any

  // -- Refinement: edges
  std::vector<double> blurs{4.0, 2.0, 1.0}; ///< Blur of the stages [px]
  int max_rounds = 8;                       ///< Solves of a stage
  double min_translation = 5e-4;            ///< Min move of a round [m]
  double min_rotation = 1.7e-4;             ///< Min move of a round [rad]
  double edge_scale = 0.5;       ///< Scale of the LiDAR images of the edges
  double edge_depth_jump = 0.1;  ///< Relative depth jump of an occluding edge
  double edge_loss = 3.0;        ///< Scale of the Cauchy loss of an edge [px]
  double edge_max_distance = 30; ///< Max distance to an image edge [px]
  int max_edge_points = 20000;   ///< Max edge points of a view, every k-th
  int bootstrap = 0;             ///< Refits of the covariance, 0 from Ceres
  int bootstrap_tile = 64;       ///< Tile of points resampled together [px]

  //////////////////////////////////////////////////////////////////////////////
  // CAMERA AND VIEWS                                                         //
  //////////////////////////////////////////////////////////////////////////////

  CameraGeometry::Ptr camera;    ///< The camera
  Vec7 extrinsic = tf_vec();     ///< T_CL, the guess, then the result
  std::vector<DirectView> views; ///< The views

  //////////////////////////////////////////////////////////////////////////////
  // RESULTS                                                                  //
  //////////////////////////////////////////////////////////////////////////////

  int num_matches = 0;            ///< Feature matches of the views
  int num_inliers = 0;            ///< Their inliers of the PnP
  int num_edge_points = 0;        ///< Edge points of the last stage
  Mat6 covariance = Mat6::Zero(); ///< Of the result [dr, dalpha]
  Vec6 sigma = Vec6::Zero();      ///< Its standard deviations [m, rad]

  //////////////////////////////////////////////////////////////////////////////
  // SETUP METHODS                                                            //
  //////////////////////////////////////////////////////////////////////////////

  /** The method, of the initial guess and the refinement, "features + edges"
   * or "guess + edges" */
  std::string method() const;

  /** Load the camera, the guess and the views of a config, see above */
  Status load(const std::string &config_path);

  /** Add the camera, an error if there is no such model */
  Status add_camera(const std::string &model,
                    const Vec2i &resolution,
                    const VecX &intrinsic);

  /** Add a view, an image (grayscale or color) and the scan at the time */
  void add_view(const cv::Mat &image, const LidarScan &scan);

  //////////////////////////////////////////////////////////////////////////////
  // INITIAL GUESS METHODS                                                    //
  //////////////////////////////////////////////////////////////////////////////

  /**
   * Improve the guess by matching features, see above. NOT_FOUND if the
   * matches have fewer than `min_inliers` inliers, FAILED_PRECONDITION
   * without the models, and IO_ERROR if OpenCV fails to load or run them.
   */
  Status match_features();

  /** The initial guess of `init`: the PnP of `match_features`, or the guess */
  Status initial_guess();

  //////////////////////////////////////////////////////////////////////////////
  // REFINEMENT METHODS                                                       //
  //////////////////////////////////////////////////////////////////////////////

  /**
   * Refine the extrinsic with non-linear least squares on the edges, see
   * above, at each of `blurs`, coarse to fine, the edge points rendered once
   * a stage, solved up to `max_rounds` times, linearized again about the
   * result, until a round barely moves the extrinsic. Then its `covariance`
   * and `sigma`, from Ceres, scaled by the reduced chi-square of the
   * residuals, optimistic as the edge points next to each other are not
   * independent. With `bootstrap` > 0, from that many refits instead, the
   * edge points drawn with replacement in tiles of `bootstrap_tile` pixels,
   * the points next to each other together.
   */
  Status refine_edges();

  //////////////////////////////////////////////////////////////////////////////
  // SOLVE METHODS                                                            //
  //////////////////////////////////////////////////////////////////////////////

  /** Calibrate: the initial guess of `init`, then `refine_edges` */
  Status solve();
};

} // namespace cartesian
