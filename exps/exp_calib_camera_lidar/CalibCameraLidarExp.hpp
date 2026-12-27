#pragma once

/**
 * CalibCameraLidarExp: the camera-LiDAR calibrator of the library,
 * `CalibCameraLidar`, with more refinements to compare in the experiments:
 * the edges of the library, the normalized information distance of the
 * intensities, and normalized gradient fields.
 *
 * Contents:
 *
 * - Similarity:
 *   - `nid`: Normalized information distance of paired values in [0, 1]
 *
 * - Normalized gradient fields:
 *   - `ngf_image`: Normalized gradient of each pixel of an image
 *   - `lidar_ngf_points`: Points of a view with strong LiDAR gradients, and
 *     the directions of the gradients
 *
 * - Calibration:
 *   - `CalibCameraLidarExp`: `CalibCameraLidar` with NID and NGF too
 *
 * Examples:
 *
 *     // How well the LiDAR intensities and the image values predict each
 *     // other, 0 if exactly, 1 if not at all
 *     const double d = nid(lidar_values, image_values, 16);
 *
 *     // The normalized gradients of an image, and the points of a view with
 *     // strong gradients of the LiDAR, intensity or depth, their directions
 *     const cv::Mat field = ngf_image(gray, 2.0);
 *     std::vector<int> ids;
 *     std::vector<Vec2> dirs;
 *     lidar_ngf_points(*camera, T_CL, pts, ranks, 0.5, 2.0, 3.0, 0.7, ids,
 *                      dirs);
 *
 *     CalibCameraLidarExp calib;
 *     RETURN_IF_ERROR(calib.load("config.yaml"));
 *     calib.init = CalibCameraLidar::Init::GUESS;
 *     calib.refine = CalibCameraLidarExp::Refine::NID;
 *     RETURN_IF_ERROR(calib.solve()); // Guess + NID
 */

#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "calib/CalibCameraLidar.hpp"
#include "camera/CameraGeometry.hpp"
#include "core/DataType.hpp"
#include "core/Status.hpp"

namespace cartesian {

/*******************************************************************************
 * SIMILARITY
 ******************************************************************************/

/**
 * Normalized information distance of the paired values `a` and `b` in
 * [0, 1], from their joint histogram of `bins` x `bins`, each value shared
 * by its 4 nearest bins with cubic B-spline weights, so that it is smooth:
 * 1 - I(a; b) / H(a, b), near 0 if one gives the other, 1 if they are
 * independent. It does not need the values to be alike, only to predict
 * each other, e.g. the reflectivity of a LiDAR and the brightness of an
 * image. With `db`, also its derivative w.r.t. each value of `b`. The
 * histograms are summed in parallel, in the same order each time.
 */
double nid(const std::vector<double> &a,
           const std::vector<double> &b,
           const int bins = 16,
           std::vector<double> *db = nullptr);

/*******************************************************************************
 * NORMALIZED GRADIENT FIELDS
 ******************************************************************************/

/**
 * The normalized gradient field of the grayscale `image`, CV_32F, blurred by
 * `blur` [px] (Haber and Modersitzki, 2006): grad I / sqrt(|grad I|^2 +
 * eps^2) of each pixel, CV_32FC2, eps `eta` times the mean |grad I|. About
 * unit along the edges and the texture, about 0 where the image is flat,
 * whatever the contrast: the directions of the gradients, compared across
 * the sensors where their values are not.
 */
cv::Mat ngf_image(const cv::Mat &image,
                  const double blur,
                  const double eta = 1.0);

/**
 * The points of a view with strong gradients of the LiDAR, seen by the
 * camera at the extrinsic `T_CL`: the intensities and the inverse depths of
 * the points rendered as `render_lidar_image` does at `scale`, blurred by
 * `blur` [px of the camera] without the holes, their normalized gradient
 * fields as `ngf_image`'s, eps `eta` times the mean gradient, and the point
 * of each pixel where one is at least `min_norm`, once a point, in `ids`,
 * the unit direction of its gradient in `normals`: of the depth where it
 * is, an occluding edge, where the images have edges whatever the
 * intensities, else of the intensity.
 */
void lidar_ngf_points(const CameraGeometry &camera,
                      const Mat4 &T_CL,
                      const std::vector<Vec3> &points,
                      const std::vector<double> &intensities,
                      const double scale,
                      const double blur,
                      const double eta,
                      const double min_norm,
                      std::vector<int> &ids,
                      std::vector<Vec2> &normals);

/*******************************************************************************
 * CALIBRATION
 ******************************************************************************/

/**
 * `CalibCameraLidar`, its initial guess, the features or the guess, then a
 * refinement of `refine`, and `method()` names them, e.g. "guess + NID":
 *
 * - `EDGES` (`refine_edges`), the library's: least squares of the distance
 *   of the LiDAR edge points to the edges of the images.
 * - `NID` (`refine_nid`): the normalized information distance of the
 *   intensities of the LiDAR points and the image values where they project,
 *   the points visible found with a z-buffer at the current extrinsic,
 *   minimized with L-BFGS on its gradient, or Nelder-Mead, at each of
 *   `blurs`, coarse to fine. Rendered again each round, until a round barely
 *   improves the NID or moves the extrinsic, or makes the NID worse, then
 *   undone. A round moves at most `max_step_translation` and
 *   `max_step_rotation`, a trust region.
 * - `NGF` (`refine_ngf`): least squares of normalized gradient fields: for
 *   each LiDAR point with a strong gradient, of intensity or depth
 *   (`lidar_ngf_points`), 1 - (n_L . n_I)^2 of the direction of its gradient
 *   n_L and the image's normalized gradient n_I where it projects
 *   (`ngf_image`), 0 where they align, either way, as the brightness of the
 *   two sensors may be inverted, and 1 where the image is flat, with a
 *   Cauchy loss, solved with Ceres at each of `blurs`. Also the
 *   `covariance` of the result, from Ceres.
 *
 * With `search`, the rotation of the guess is searched first by NID, its
 * translation kept (`search_rotation`), for a guess of the translation only.
 * The NID at the guess and at the result, `initial_nid` and `final_nid`,
 * compare the methods whatever the refinement.
 *
 *     CalibCameraLidarExp calib;
 *     RETURN_IF_ERROR(calib.load("config.yaml"));
 *     calib.aliked_model = "aliked-n16rot-top1k-640.onnx";
 *     calib.lightglue_model = "aliked_lightglue.onnx";
 *     calib.refine = CalibCameraLidarExp::Refine::NGF;
 *     RETURN_IF_ERROR(calib.solve()); // Features + NGF
 *     printf("%s: nid %f -> %f\n", calib.method().c_str(), calib.initial_nid,
 *            calib.final_nid);
 */
struct CalibCameraLidarExp : CalibCameraLidar {
  using Ptr = std::shared_ptr<CalibCameraLidarExp>; ///< Shared pointer

  //////////////////////////////////////////////////////////////////////////////
  // SETTINGS                                                                 //
  //////////////////////////////////////////////////////////////////////////////

  /** The refinement, see `refine_edges`, `refine_nid` and `refine_ngf` */
  enum class Refine {
    EDGES, ///< Least squares of the edges and the images' edges
    NID,   ///< The NID of the intensities and the images
    NGF,   ///< Least squares of the normalized gradient fields
  };

  // -- Method
  Refine refine = Refine::EDGES; ///< The refinement
  bool search = false;           ///< Search the rotation of the guess first

  // -- Rendering, of the NID
  int cell = 8;            ///< Pixels of a cell of the z-buffer
  double min_depth = 0.5;  ///< Min depth of a point [m]
  double depth_tol = 0.05; ///< Relative depth behind the nearest, visible
  int max_points = 300000; ///< Max visible points of a view, every k-th

  // -- Search
  double search_blur = 8.0;  ///< Blur of the search [px]
  double search_range = 0.1; ///< Range of the grid about the best axes [rad]
  double search_step = 0.05; ///< Step of the grid [rad]

  // -- Refinement: NID
  int nid_bins = 16;                  ///< Bins of the NID histograms
  int max_evals = 600;                ///< Cost evaluations of a round
  bool use_gradient = true;           ///< L-BFGS, or Nelder-Mead
  double step_translation = 0.02;     ///< First step of Nelder-Mead [m]
  double step_rotation = 0.01;        ///< First step of Nelder-Mead [rad]
  double nid_tol = 1e-5;              ///< Min NID improvement of a round
  double max_step_translation = 0.05; ///< Max move of a round [m]
  double max_step_rotation = 0.035;   ///< Max move of a round [rad]

  // -- Refinement: NGF
  double ngf_scale = 0.5;     ///< Scale of the LiDAR images of the gradients
  double ngf_eta = 1.0;       ///< Of the image's eps, times its mean gradient
  double ngf_lidar_eta = 3.0; ///< Of the LiDAR's eps, the strong gradients
  double ngf_min_norm = 0.7;  ///< Min normalized gradient of a LiDAR point
  double ngf_loss = 0.5;      ///< Scale of the Cauchy loss of a point
  int max_ngf_points = 20000; ///< Max points of a view, every k-th

  //////////////////////////////////////////////////////////////////////////////
  // RESULTS                                                                  //
  //////////////////////////////////////////////////////////////////////////////

  double initial_nid = 0.0; ///< Mean NID of the views at the guess, no blur
  double final_nid = 0.0;   ///< Mean NID of the views at the result, no blur
  int num_ngf_points = 0;   ///< NGF points of the last stage, `NGF`

  //////////////////////////////////////////////////////////////////////////////
  // SETUP METHODS                                                            //
  //////////////////////////////////////////////////////////////////////////////

  /** The method, of the initial guess and the refinement, e.g. "guess +
   * NID", "search + NID" with `search` */
  std::string method() const;

  //////////////////////////////////////////////////////////////////////////////
  // COST METHODS                                                             //
  //////////////////////////////////////////////////////////////////////////////

  /**
   * The points of each view visible from the camera at the extrinsic `T_CL`,
   * `render_lidar`'s, thinned to `max_points`, every k-th
   */
  std::vector<std::vector<int>> render_views(const Vec7 &T_CL) const;

  /**
   * Mean NID of the views at the extrinsic `T_CL`, of the points `visible`
   * of each view, on the `images`, the images of the views blurred. With
   * `grad`, also its gradient w.r.t. the extrinsic, [dr, dalpha], r + dr and
   * C * exp(dalpha). The points of each view in parallel.
   */
  double cost(const Vec7 &T_CL,
              const std::vector<std::vector<int>> &visible,
              const std::vector<cv::Mat> &images,
              Vec6 *grad = nullptr) const;

  //////////////////////////////////////////////////////////////////////////////
  // INITIAL GUESS METHODS                                                    //
  //////////////////////////////////////////////////////////////////////////////

  /**
   * Search the rotation of the extrinsic, its translation kept: the 24
   * rotations of the axes of the LiDAR onto the axes of the camera, then a
   * grid of `search_range` in steps of `search_step` about each axis around
   * the best, the one of the least NID, the images blurred by `search_blur`.
   * For a guess of the translation only, e.g. 0, a LiDAR near the camera
   */
  Status search_rotation();

  //////////////////////////////////////////////////////////////////////////////
  // REFINEMENT METHODS                                                       //
  //////////////////////////////////////////////////////////////////////////////

  /**
   * Refine the extrinsic on the NID, see above: at each of `blurs`, coarse to
   * fine, the points rendered, L-BFGS or Nelder-Mead on `cost`, a round at
   * most `max_step_translation` and `max_step_rotation`, undone if it makes
   * the NID of the points rendered again worse, until a round barely
   * improves the NID or moves the extrinsic
   */
  Status refine_nid();

  /**
   * Refine the extrinsic on the normalized gradient fields, see above: at
   * each of `blurs`, coarse to fine, the points rendered once a stage,
   * solved up to `max_rounds` times, linearized again about the result,
   * until a round barely moves the extrinsic. Then its `covariance` and
   * `sigma`, from Ceres, scaled by the reduced chi-square of the residuals,
   * optimistic as the points next to each other are not independent.
   */
  Status refine_ngf();

  //////////////////////////////////////////////////////////////////////////////
  // SOLVE METHODS                                                            //
  //////////////////////////////////////////////////////////////////////////////

  /**
   * Calibrate: the initial guess of `init`, the rotation searched with
   * `search`, then the refinement of `refine`, and the NID at the guess and
   * at the result
   */
  Status solve();
};

} // namespace cartesian
