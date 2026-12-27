#include "CalibCameraLidar.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <numeric>
#include <random>

#include <ceres/ceres.h>
#include <opencv2/core/eigen.hpp>
#include <opencv2/features.hpp>
#include <opencv2/geometry.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "../ceres/CeresCovariance.hpp"
#include "../core/LinearAlgebra.hpp"
#include "../core/Transform.hpp"
#include "../core/YamlConfig.hpp"
#include "../factors/ParamBlock.hpp"

namespace cartesian {

/*******************************************************************************
 * RENDERING
 ******************************************************************************/

std::vector<int> render_lidar(const CameraGeometry &camera,
                              const Mat4 &T_CL,
                              const std::vector<Vec3> &points,
                              const int cell,
                              const double min_depth,
                              const double depth_tol) {
  // The points in the image, their cell and depth
  const auto &model = camera.camera_model;
  const auto &res = camera.resolution;
  const int cols = (res.x() + cell - 1) / cell;
  const int rows = (res.y() + cell - 1) / cell;
  const double inf = std::numeric_limits<double>::max();
  std::vector<double> nearest(cols * rows, inf);
  std::vector<std::pair<int, double>> cells(points.size(), {-1, 0.0});
  for (size_t i = 0; i < points.size(); i++) {
    const Vec3 p_C = tf_point(T_CL, points[i]);
    if (p_C.z() < min_depth) {
      continue;
    }
    Vec2 z;
    if (model->project(res, camera.intrinsic, p_C, z) != 0) {
      continue;
    }
    const int c = static_cast<int>(z.y()) / cell * cols;
    const int k = c + static_cast<int>(z.x()) / cell;
    const double depth = p_C.norm();
    cells[i] = {k, depth};
    nearest[k] = std::min(nearest[k], depth);
  }

  // The points within the tolerance of the nearest of their cell
  std::vector<int> visible;
  for (size_t i = 0; i < points.size(); i++) {
    const auto &[k, depth] = cells[i];
    if (k >= 0 && depth <= nearest[k] * (1.0 + depth_tol)) {
      visible.push_back(i);
    }
  }
  return visible;
}

/*******************************************************************************
 * INTENSITIES
 ******************************************************************************/

std::vector<double> rank_intensities(const std::vector<double> &intensities) {
  const size_t n = intensities.size();
  std::vector<size_t> order(n);
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
    return intensities[a] < intensities[b];
  });

  // Equal intensities get the same rank, the mean of theirs
  std::vector<double> ranks(n, 0.0);
  size_t i = 0;
  while (i < n) {
    size_t j = i;
    while (j + 1 < n && intensities[order[j + 1]] == intensities[order[i]]) {
      j++;
    }
    const double rank = (n > 1) ? 0.5 * (i + j) / (n - 1) : 0.0;
    for (size_t k = i; k <= j; k++) {
      ranks[order[k]] = rank;
    }
    i = j + 1;
  }
  return ranks;
}

/*******************************************************************************
 * FEATURE MATCHING
 ******************************************************************************/

/**
 * Fill the holes of a rendered LiDAR image once: a pixel without a point
 * takes the nearest point of its 8 neighbours, `index` and `depth` of them
 */
static void fill_holes(cv::Mat &index, cv::Mat &depth) {
  const cv::Mat index0 = index.clone();
  const cv::Mat depth0 = depth.clone();
  for (int v = 0; v < index.rows; v++) {
    for (int u = 0; u < index.cols; u++) {
      if (index0.at<int>(v, u) >= 0) {
        continue;
      }
      for (int dv = -1; dv <= 1; dv++) {
        for (int du = -1; du <= 1; du++) {
          const int vn = v + dv;
          const int un = u + du;
          const bool in_v = vn >= 0 && vn < index.rows;
          const bool in_u = un >= 0 && un < index.cols;
          if (!in_v || !in_u || index0.at<int>(vn, un) < 0) {
            continue;
          }
          const float d = depth0.at<float>(vn, un);
          if (d < depth.at<float>(v, u)) {
            depth.at<float>(v, u) = d;
            index.at<int>(v, u) = index0.at<int>(vn, un);
          }
        }
      }
    }
  }
}

void render_lidar_image(const CameraGeometry &camera,
                        const Mat4 &T_CL,
                        const std::vector<Vec3> &points,
                        const std::vector<double> &intensities,
                        const double scale,
                        const int fill,
                        cv::Mat &image,
                        cv::Mat &index) {
  // The nearest point of each pixel, of the points visible, the ones behind
  // others hidden by the coarse z-buffer of `render_lidar`
  const auto &model = camera.camera_model;
  const auto &res = camera.resolution;
  const int w = std::max(1, static_cast<int>(std::round(res.x() * scale)));
  const int h = std::max(1, static_cast<int>(std::round(res.y() * scale)));
  const float inf = std::numeric_limits<float>::max();
  cv::Mat depth(h, w, CV_32F, cv::Scalar(inf));
  index = cv::Mat(h, w, CV_32S, cv::Scalar(-1));
  for (const int i : render_lidar(camera, T_CL, points)) {
    const Vec3 p_C = tf_point(T_CL, points[i]);
    Vec2 z;
    if (model->project(res, camera.intrinsic, p_C, z) != 0) {
      continue;
    }
    const int u = std::clamp(static_cast<int>(z.x() * scale), 0, w - 1);
    const int v = std::clamp(static_cast<int>(z.y() * scale), 0, h - 1);
    const float d = p_C.norm();
    if (d < depth.at<float>(v, u)) {
      depth.at<float>(v, u) = d;
      index.at<int>(v, u) = i;
    }
  }

  // The holes between the points filled
  for (int pass = 0; pass < fill; pass++) {
    fill_holes(index, depth);
  }

  // The intensities of the points of the pixels
  image = cv::Mat(h, w, CV_8U, cv::Scalar(0));
  for (int v = 0; v < h; v++) {
    for (int u = 0; u < w; u++) {
      const int i = index.at<int>(v, u);
      if (i >= 0) {
        image.at<uchar>(v, u) = cv::saturate_cast<uchar>(255 * intensities[i]);
      }
    }
  }
}

cv::Mat shade_lidar_image(const Mat4 &T_CL,
                          const std::vector<Vec3> &points,
                          const cv::Mat &index,
                          const int step) {
  // The point of a pixel in the camera frame, if any
  auto point = [&](const int u, const int v, Vec3 &p_C) {
    if (u < 0 || v < 0 || u >= index.cols || v >= index.rows) {
      return false;
    }
    const int i = index.at<int>(v, u);
    if (i < 0) {
      return false;
    }
    p_C = tf_point(T_CL, points[i]);
    return true;
  };

  // The normal from the points `step` pixels away on either side, the holes
  // filled copy a point, the neighbours next to it can be the same
  cv::Mat image(index.size(), CV_8U, cv::Scalar(0));
  for (int v = 0; v < index.rows; v++) {
    for (int u = 0; u < index.cols; u++) {
      Vec3 p;
      Vec3 left;
      Vec3 right;
      Vec3 up;
      Vec3 down;
      if (!point(u, v, p) || !point(u - step, v, left)) {
        continue;
      }
      if (!point(u + step, v, right) || !point(u, v - step, up)) {
        continue;
      }
      if (!point(u, v + step, down)) {
        continue;
      }
      const Vec3 n = (right - left).cross(down - up);
      if (n.norm() < 1e-9) {
        continue;
      }
      const double shade = std::abs(n.normalized().dot(p.normalized()));
      image.at<uchar>(v, u) = cv::saturate_cast<uchar>(255 * shade);
    }
  }
  return image;
}

StatusOr<Mat4> extrinsic_from_matches(const CameraGeometry &camera,
                                      const std::vector<Vec3> &p_L,
                                      const std::vector<Vec2> &z,
                                      const double threshold,
                                      const int min_inliers,
                                      std::vector<int> *inliers) {
  // The points, and the rays of their pixels on the plane z = 1
  std::vector<cv::Point3d> object;
  std::vector<cv::Point2d> rays;
  std::vector<int> ids;
  const size_t n = std::min(p_L.size(), z.size());
  for (size_t i = 0; i < n; i++) {
    Vec3 ray;
    camera.back_project(z[i], ray);
    if (ray.z() < 1e-6) {
      continue;
    }
    object.emplace_back(p_L[i].x(), p_L[i].y(), p_L[i].z());
    rays.emplace_back(ray.x() / ray.z(), ray.y() / ray.z());
    ids.push_back(i);
  }
  const int num_matches = object.size();
  if (num_matches < std::max(min_inliers, 4)) {
    return STATUS_ERROR(NOT_FOUND, "Only %d matches!", num_matches);
  }

  // PnP with RANSAC, the threshold on the plane z = 1 by the focal length at
  // the center of the image
  const double f = camera.project_jacobian(Vec3{0.0, 0.0, 1.0})(0, 0);
  const float th = threshold / f;
  const cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
  const auto D = cv::noArray();
  const auto &o = object;
  const auto &q = rays;
  const int it = 2000;
  const double p = 0.999;
  cv::Mat rv;
  cv::Mat tv;
  std::vector<int> in;
  const bool ok = cv::solvePnPRansac(o, q, K, D, rv, tv, false, it, th, p, in);
  const int num_inliers = in.size();
  if (ok == false || num_inliers < min_inliers) {
    const int m = num_matches;
    const char *msg = "Only %d inliers of %d matches!";
    return STATUS_ERROR(NOT_FOUND, msg, num_inliers, m);
  }

  // Refined on the inliers
  std::vector<cv::Point3d> object_in;
  std::vector<cv::Point2d> rays_in;
  for (const int i : in) {
    object_in.push_back(object[i]);
    rays_in.push_back(rays[i]);
  }
  cv::solvePnPRefineLM(object_in, rays_in, K, D, rv, tv);
  cv::Mat R;
  cv::Rodrigues(rv, R);
  Mat3 C;
  Vec3 r;
  cv::cv2eigen(R, C);
  cv::cv2eigen(tv, r);
  if (inliers) {
    inliers->clear();
    for (const int i : in) {
      inliers->push_back(ids[i]);
    }
  }
  return tf(C, r);
}

/*******************************************************************************
 * EDGES
 ******************************************************************************/

/** The Canny edges of a grayscale image, CV_8U, thresholds from Otsu's */
static cv::Mat canny(const cv::Mat &gray) {
  cv::Mat binary;
  const auto otsu = cv::THRESH_BINARY | cv::THRESH_OTSU;
  const double high = cv::threshold(gray, binary, 0, 255, otsu);
  cv::Mat edges;
  cv::Canny(gray, edges, 0.5 * high, high);
  return edges;
}

std::vector<int> lidar_edge_points(const CameraGeometry &camera,
                                   const Mat4 &T_CL,
                                   const std::vector<Vec3> &points,
                                   const std::vector<double> &intensities,
                                   const double scale,
                                   const double depth_jump) {
  // The points of the pixels, and their depths
  cv::Mat image;
  cv::Mat index;
  const auto &I = intensities;
  render_lidar_image(camera, T_CL, points, I, scale, 2, image, index);
  cv::Mat depth(index.size(), CV_32F, cv::Scalar(0));
  for (int v = 0; v < index.rows; v++) {
    for (int u = 0; u < index.cols; u++) {
      const int i = index.at<int>(v, u);
      if (i >= 0) {
        depth.at<float>(v, u) = tf_point(T_CL, points[i]).norm();
      }
    }
  }

  // The occluding edges, a pixel nearer than a neighbour by `depth_jump`,
  // and the intensity edges
  const cv::Mat edges = canny(image);
  std::vector<bool> on_edge(points.size(), false);
  const int du[4] = {1, -1, 0, 0};
  const int dv[4] = {0, 0, 1, -1};
  for (int v = 0; v < index.rows; v++) {
    for (int u = 0; u < index.cols; u++) {
      const int i = index.at<int>(v, u);
      if (i < 0) {
        continue;
      }
      bool edge = edges.at<uchar>(v, u) > 0;
      const float d = depth.at<float>(v, u);
      for (int k = 0; k < 4 && edge == false; k++) {
        const int un = u + du[k];
        const int vn = v + dv[k];
        if (un < 0 || vn < 0 || un >= index.cols || vn >= index.rows) {
          continue;
        }
        const float dn = depth.at<float>(vn, un);
        edge = (dn > 0.0f && d < dn * (1.0 - depth_jump));
      }
      on_edge[i] = on_edge[i] || edge;
    }
  }

  std::vector<int> ids;
  for (size_t i = 0; i < on_edge.size(); i++) {
    if (on_edge[i]) {
      ids.push_back(i);
    }
  }
  return ids;
}

cv::Mat edge_distance_image(const cv::Mat &image,
                            const double blur,
                            const double max_distance) {
  cv::Mat gray;
  image.convertTo(gray, CV_8U, 255.0);
  if (blur > 0.0) {
    cv::GaussianBlur(gray, gray, cv::Size(0, 0), blur);
  }
  const cv::Mat not_edges = (canny(gray) == 0);
  cv::Mat dist;
  cv::distanceTransform(not_edges, dist, cv::DIST_L2, cv::DIST_MASK_PRECISE);
  cv::min(dist, max_distance, dist);
  return dist;
}

/*******************************************************************************
 * CALIBRATION
 ******************************************************************************/

////////////////////////////////////////////////////////////////////////////////
// SETUP METHODS                                                              //
////////////////////////////////////////////////////////////////////////////////

std::string CalibCameraLidar::method() const {
  return (init == Init::FEATURES) ? "features + edges" : "guess + edges";
}

Status CalibCameraLidar::load(const std::string &config_path) {
  ASSIGN_OR_RETURN(const YamlConfig config, YamlConfig::load(config_path));
  fs::path data_path;
  std::string model;
  Vec2i resolution;
  VecX intrinsic;
  RETURN_IF_ERROR(parse(config, "data_path", data_path));
  RETURN_IF_ERROR(parse(config, "cam0.camera_model", model));
  RETURN_IF_ERROR(parse(config, "cam0.resolution", resolution));
  RETURN_IF_ERROR(parse(config, "cam0.intrinsic", intrinsic));
  RETURN_IF_ERROR(parse(config, "lidar0.extrinsic", extrinsic, true));
  RETURN_IF_ERROR(add_camera(model, resolution, intrinsic));

  // The files by timestamp, their names
  auto list = [](const fs::path &dir, const std::string &ext) {
    std::map<timestamp_t, fs::path> files;
    if (fs::is_directory(dir)) {
      for (const auto &entry : fs::directory_iterator(dir)) {
        const auto &p = entry.path();
        if (p.extension() == ext) {
          files[std::stoll(p.stem().string())] = p;
        }
      }
    }
    return files;
  };
  const auto images = list(data_path / "cam0" / "data", ".png");
  const auto scans = list(data_path / "lidar0" / "data", ".pcd");
  if (images.empty() || scans.empty()) {
    const char *p = data_path.c_str();
    return STATUS_ERROR(NOT_FOUND, "No images or scans in [%s]!", p);
  }

  // Each image with the scan nearest it
  for (const auto &[ts, image_path] : images) {
    auto it = scans.lower_bound(ts);
    const bool last = (it == scans.end());
    const bool first = (it == scans.begin());
    if (last || (!first && ts - std::prev(it)->first < it->first - ts)) {
      it = std::prev(it);
    }
    const auto gray = cv::IMREAD_GRAYSCALE;
    const cv::Mat image = cv::imread(image_path.string(), gray);
    if (image.empty()) {
      const char *p = image_path.c_str();
      return STATUS_ERROR(IO_ERROR, "Failed to load [%s]!", p);
    }
    ASSIGN_OR_RETURN(const auto scan, LidarScan::load(it->second));
    add_view(image, *scan);
  }
  return {};
}

Status CalibCameraLidar::add_camera(const std::string &model,
                                    const Vec2i &resolution,
                                    const VecX &intrinsic) {
  const auto &res = resolution;
  ASSIGN_OR_RETURN(camera, CameraGeometry::create(0, model, res, intrinsic));
  return {};
}

void CalibCameraLidar::add_view(const cv::Mat &image, const LidarScan &scan) {
  DirectView view;
  cv::Mat gray = image;
  if (image.channels() == 3) {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  }
  gray.convertTo(view.image, CV_32F, 1.0 / 255.0);

  // Every point, the intensities as their ranks
  const int n = scan.points.size();
  const bool has = scan.intensities.size() == scan.points.size();
  std::vector<double> intensities;
  for (int i = 0; i < n; i++) {
    view.points.push_back(scan.points[i]);
    intensities.push_back(has ? scan.intensities[i] : 0.0);
  }
  view.intensities = rank_intensities(intensities);
  views.push_back(view);
}

////////////////////////////////////////////////////////////////////////////////
// INITIAL GUESS METHODS                                                      //
////////////////////////////////////////////////////////////////////////////////

static std::vector<Mat3> axis_rotations() {
  std::vector<Mat3> rotations;
  const int perms[6][3] =
      {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
  for (const auto &perm : perms) {
    for (int signs = 0; signs < 8; signs++) {
      Mat3 C = Mat3::Zero();
      for (int i = 0; i < 3; i++) {
        C(i, perm[i]) = (signs >> i & 1) ? -1.0 : 1.0;
      }
      if (C.determinant() > 0.0) {
        rotations.push_back(C);
      }
    }
  }
  return rotations;
}

/** Keypoints and descriptors of an image, for LightGlue */
struct ImageFeatures {
  std::vector<cv::KeyPoint> keypoints; ///< Keypoints
  cv::Mat descriptors;                 ///< Their descriptors
  cv::Mat xy;                          ///< Their pixels, N x 2, CV_32F
  cv::Size size;                       ///< Size of the image
};

/** The ALIKED features of a grayscale image, CV_8U */
static ImageFeatures detect(cv::ALIKED &aliked, const cv::Mat &gray) {
  ImageFeatures features;
  cv::Mat bgr;
  cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);
  auto &kps = features.keypoints;
  aliked.detectAndCompute(bgr, cv::noArray(), kps, features.descriptors);
  features.xy = cv::Mat(kps.size(), 2, CV_32F);
  for (size_t i = 0; i < kps.size(); i++) {
    features.xy.at<float>(i, 0) = kps[i].pt.x;
    features.xy.at<float>(i, 1) = kps[i].pt.y;
  }
  features.size = gray.size();
  return features;
}

Status CalibCameraLidar::match_features() {
  if (camera == nullptr || views.empty()) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No camera or views added!");
  }
  if (aliked_model.empty() || lightglue_model.empty()) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No ALIKED or LightGlue model!");
  }

  // The rotations tried, the guess's, and the 24 of the axes with
  // `search_axes`, the translation of the guess
  std::vector<Mat3> rotations{tf_rot(tf(extrinsic))};
  if (search_axes) {
    for (const Mat3 &C : axis_rotations()) {
      rotations.push_back(C);
    }
  }
  const Vec3 r = extrinsic.head<3>();

  // OpenCV throws if the models fail to load or run
  int best_inliers = -1;
  Mat4 best;
  try {
    cv::ALIKED::Params params;
    params.inputSize = cv::Size(feature_size, feature_size);
    auto aliked = cv::ALIKED::create(aliked_model, params);
    auto lightglue = cv::LightGlueMatcher::create(lightglue_model);

    // The features of the camera images
    std::vector<ImageFeatures> cam_features;
    for (const auto &view : views) {
      cv::Mat gray;
      view.image.convertTo(gray, CV_8U, 255.0);
      cam_features.push_back(detect(*aliked, gray));
    }

    // The LiDAR of each view rendered at the extrinsic `T`, its features
    // matched to the camera's, and the points of the matches
    auto match_at = [&](const Mat4 &T,
                        std::vector<Vec3> &p_L,
                        std::vector<Vec2> &z) {
      for (size_t v = 0; v < views.size(); v++) {
        const auto &view = views[v];
        const auto &cam = cam_features[v];
        const auto &pts = view.points;
        const auto &I = view.intensities;
        const double s = feature_scale;
        const int f = feature_fill;
        cv::Mat image;
        cv::Mat index;
        render_lidar_image(*camera, T, pts, I, s, f, image, index);

        // Not a view whose LiDAR covers little of the image, e.g. out of
        // the view at the rotation: nothing to match, and OpenCV's LightGlue
        // divides by zero if it finds no match (GatherND, OpenCV 5.0)
        const double covered = cv::countNonZero(index >= 0);
        const double coverage = covered / index.total();
        if (coverage < min_coverage) {
          continue;
        }
        // The matches of an image of the LiDAR, and their points
        auto match = [&](const cv::Mat &lidar_image) {
          const ImageFeatures lidar = detect(*aliked, lidar_image);
          lightglue->setPairInfo(lidar.xy, cam.xy, lidar.size, cam.size);
          std::vector<cv::DMatch> matches;
          lightglue->match(lidar.descriptors, cam.descriptors, matches);
          for (const auto &m : matches) {
            const auto &a = lidar.keypoints[m.queryIdx].pt;
            const auto &b = cam.keypoints[m.trainIdx].pt;
            const int c = index.cols - 1;
            const int r = index.rows - 1;
            const int u = std::clamp<int>(std::round(a.x), 0, c);
            const int w = std::clamp<int>(std::round(a.y), 0, r);
            const int i = index.at<int>(w, u);
            if (i >= 0) {
              p_L.push_back(pts[i]);
              z.emplace_back(b.x, b.y);
            }
          }
        };
        match(image);
        if (match_shading) {
          match(shade_lidar_image(T, pts, index));
        }
      }
    };

    // The extrinsic of the matches rendered at `T`, kept if it has more
    // inliers than the best and its translation is within the prior, a
    // LiDAR near the camera, the PnP of a wrong guess can be metres away
    auto try_at = [&](const Mat4 &T) {
      std::vector<Vec3> p_L;
      std::vector<Vec2> z;
      match_at(T, p_L, z);
      std::vector<int> in;
      const double th = pnp_threshold;
      const auto T_pnp = extrinsic_from_matches(*camera, p_L, z, th, 4, &in);
      const int num_in = in.size();
      if (T_pnp.ok() == false || num_in <= best_inliers) {
        return false;
      }
      const double dist = tf_trans(*T_pnp).norm();
      if (max_translation > 0.0 && dist > max_translation) {
        if (verbose) {
          printf("features: PnP of %d inliers %.2f m away, ", num_in, dist);
          printf("beyond max_translation\n");
        }
        return false;
      }
      best_inliers = num_in;
      best = *T_pnp;
      num_matches = p_L.size();
      return true;
    };

    // The rotations, then rendered again at the best extrinsic and matched
    // again, a rendering more like the images, while it gains inliers
    for (const Mat3 &C : rotations) {
      try_at(tf(C, r));
    }
    for (int k = 0; k < rematch_iters && best_inliers > 0; k++) {
      if (try_at(best) == false) {
        break;
      }
      if (verbose) {
        printf("features: rematch %d, %d inliers\n", k, best_inliers);
      }
    }
  } catch (const cv::Exception &e) {
    return STATUS_ERROR(IO_ERROR, "OpenCV failed: %s", e.what());
  }

  if (best_inliers < min_inliers) {
    const int n = std::max(best_inliers, 0);
    return STATUS_ERROR(NOT_FOUND, "Only %d inliers of the matches!", n);
  }
  num_inliers = best_inliers;
  extrinsic = tf_vec(best);
  if (verbose) {
    printf("features: %d matches, ", num_matches);
    printf("%d inliers of the PnP\n", num_inliers);
  }
  return {};
}

Status CalibCameraLidar::initial_guess() {
  switch (init) {
    case Init::GUESS: return {};
    case Init::FEATURES: return match_features();
  }
  return {};
}

////////////////////////////////////////////////////////////////////////////////
// REFINEMENT METHODS                                                         //
////////////////////////////////////////////////////////////////////////////////

/**
 * The point `p_L` at the extrinsic `T0` plus a change [dr, dalpha] in the
 * camera frame, and the Jacobian of its projection w.r.t. the change, for the
 * residuals of `refine_edges`. False if it does not project.
 */
static bool project_change(const CameraGeometry &camera,
                           const Vec7 &T0,
                           const Vec3 &p_L,
                           const double *x,
                           Vec2 &z,
                           Eigen::Matrix<double, 2, 6> *J) {
  Vec7 T_x;
  ParamBlock::plus(ParamBlock::EXTRINSIC, T0.data(), x, T_x.data());
  const Mat4 T = tf(T_x);
  const Vec3 p_C = tf_point(T, p_L);
  const auto &model = camera.camera_model;
  const auto &res = camera.resolution;
  if (p_C.z() < 0.1 || model->project(res, camera.intrinsic, p_C, z) != 0) {
    return false;
  }
  if (J) {
    Eigen::Matrix<double, 3, 6> J_pose;
    J_pose << Mat3::Identity(), -tf_rot(T) * skew(p_L);
    *J = camera.project_jacobian(p_C) * J_pose;
  }
  return true;
}

/** The distance to the image edges at the projection of an edge point */
struct EdgeResidual : ceres::SizedCostFunction<1, 6> {
  const CameraGeometry &camera;
  const Vec7 T0;
  const Vec3 p_L;
  const cv::Mat &dist; ///< `edge_distance_image` of the view
  const double far;    ///< Its max distance, of a point out of the image

  EdgeResidual(const CameraGeometry &camera,
               const Vec7 &T0,
               const Vec3 &p_L,
               const cv::Mat &dist,
               const double far)
      : camera{camera}, T0{T0}, p_L{p_L}, dist{dist}, far{far} {}

  bool Evaluate(double const *const *x, double *r, double **J) const override {
    Vec2 z;
    Eigen::Matrix<double, 2, 6> J_z;
    const bool want_J = (J && J[0]);
    if (!project_change(camera, T0, p_L, x[0], z, want_J ? &J_z : nullptr)) {
      r[0] = far;
      if (want_J) {
        Eigen::Map<Vec6>{J[0]}.setZero();
      }
      return true;
    }

    // The distance at the projection, bilinear, and its gradient
    const int u = std::min(static_cast<int>(z.x()), dist.cols - 2);
    const int w = std::min(static_cast<int>(z.y()), dist.rows - 2);
    const double du = z.x() - u;
    const double dw = z.y() - w;
    const float *r0 = dist.ptr<float>(w);
    const float *r1 = dist.ptr<float>(w + 1);
    const double top = (1 - du) * r0[u] + du * r0[u + 1];
    const double bottom = (1 - du) * r1[u] + du * r1[u + 1];
    r[0] = (1 - dw) * top + dw * bottom;
    if (want_J) {
      const double gu = (1 - dw) * (r0[u + 1] - r0[u]);
      const double gu1 = dw * (r1[u + 1] - r1[u]);
      const Vec2 g{gu + gu1, bottom - top};
      Eigen::Map<Vec6>{J[0]} = (g.transpose() * J_z).transpose();
    }
    return true;
  }
};

Status CalibCameraLidar::refine_edges() {
  // The edge points, by view, and the distances to the image edges
  std::vector<std::vector<Vec3>> edges(views.size());
  std::vector<cv::Mat> dists;

  // The problem of a change [dr, dalpha] of the extrinsic `T0`, the residuals
  // of the points, each weighted by `w` of its tile, the times it is drawn by
  // the bootstrap, all once without
  auto build = [&](ceres::Problem &problem,
                   const Vec7 &T0,
                   Vec6 &dx,
                   const std::vector<std::vector<int>> *tiles = nullptr,
                   const std::vector<int> *counts = nullptr) {
    auto weight = [&](const int tile) { return counts ? (*counts)[tile] : 1; };
    const double far = edge_max_distance;
    const auto own = ceres::TAKE_OWNERSHIP;
    for (size_t v = 0; v < views.size(); v++) {
      for (size_t i = 0; i < edges[v].size(); i++) {
        const int w = tiles ? weight((*tiles)[v][i]) : 1;
        if (w == 0) {
          continue;
        }
        const Vec3 &p = edges[v][i];
        auto *f = new EdgeResidual{*camera, T0, p, dists[v], far};
        auto *cauchy = new ceres::CauchyLoss(edge_loss);
        auto *loss = new ceres::ScaledLoss(cauchy, w, own);
        problem.AddResidualBlock(f, loss, dx.data());
      }
    }
  };

  for (const double blur : blurs) {
    // The distances to the edges of the images, blurred
    dists.clear();
    for (const auto &view : views) {
      const double far = edge_max_distance;
      dists.push_back(edge_distance_image(view.image, blur, far));
    }

    // The edge points of the stage, rendered once at its start: rendered
    // again each round, they change, and the result jitters with them
    num_edge_points = 0;
    const Mat4 T_start = tf(extrinsic);
    for (size_t v = 0; v < views.size(); v++) {
      const auto &pts = views[v].points;
      const auto &I = views[v].intensities;
      const double s = edge_scale;
      const double jump = edge_depth_jump;
      auto ids = lidar_edge_points(*camera, T_start, pts, I, s, jump);
      const size_t m = max_edge_points;
      const size_t k = (m > 0 && ids.size() > m) ? ids.size() / m + 1 : 1;
      edges[v].clear();
      for (size_t j = 0; j < ids.size(); j += k) {
        edges[v].push_back(pts[ids[j]]);
      }
      num_edge_points += edges[v].size();
    }

    // Solve, linearized again about the result, until it settles
    for (int round = 0; round < max_rounds; round++) {
      const Vec7 T0 = extrinsic;
      Vec6 dx = Vec6::Zero();
      ceres::Problem problem;
      build(problem, T0, dx);
      if (problem.NumResidualBlocks() == 0) {
        return STATUS_ERROR(NOT_FOUND, "No edge points!");
      }
      ceres::Solver::Options options;
      options.max_num_iterations = 50;
      options.linear_solver_type = ceres::DENSE_QR;
      options.logging_type = ceres::SILENT;
      ceres::Solver::Summary summary;
      ceres::Solve(options, &problem, &summary);
      const auto type = ParamBlock::EXTRINSIC;
      ParamBlock::plus(type, T0.data(), dx.data(), extrinsic.data());
      if (verbose) {
        const double dr = dx.head<3>().norm();
        const double dalpha = dx.tail<3>().norm() * 180.0 / M_PI;
        const double c0 = summary.initial_cost;
        const double c1 = summary.final_cost;
        printf("edges blur %.1f round %d: ", blur, round);
        printf("%d points, cost %.1f -> %.1f, ", num_edge_points, c0, c1);
        printf("|dr| %.4f m, |dalpha| %.4f deg\n", dr, dalpha);
      }

      // Settled: the extrinsic barely moves
      const bool small_r = dx.head<3>().norm() < min_translation;
      const bool small_alpha = dx.tail<3>().norm() < min_rotation;
      if (small_r && small_alpha) {
        break;
      }
    }
  }

  // The covariance of the result, its residuals about it, scaled by their
  // reduced chi-square, the residuals have no noise model. The edge points
  // next to each other are not independent, it is optimistic.
  Vec6 dx = Vec6::Zero();
  ceres::Problem problem;
  build(problem, extrinsic, dx);
  double cost = 0.0;
  const auto eval = ceres::Problem::EvaluateOptions();
  problem.Evaluate(eval, &cost, nullptr, nullptr, nullptr);
  const int dof = problem.NumResiduals() - 6;
  const double variance = (dof > 0) ? 2.0 * cost / dof : 1.0;
  CeresCovariance estimator;
  const CeresCovariance::Params params{{"T", dx.data()}};
  const Status estimated = estimator.estimate(problem, params, variance);
  if (estimated.ok()) {
    covariance = estimator.get_covariance("T");
    sigma = estimator.get_sigma("T");
  }
  if (bootstrap <= 0) {
    return {};
  }

  // The bootstrap instead: the tiles of the edge points of each view, where
  // they project, the points next to each other together
  const Mat4 T = tf(extrinsic);
  std::map<std::array<int, 3>, int> tile_ids;
  auto tile_of = [&](const int v, const Vec2 &z) {
    const int u = std::floor(z.x() / bootstrap_tile);
    const int w = std::floor(z.y() / bootstrap_tile);
    const std::array<int, 3> key{v, u, w};
    const int n = tile_ids.size();
    return tile_ids.emplace(key, n).first->second;
  };
  std::vector<std::vector<int>> tiles(views.size());
  for (size_t v = 0; v < views.size(); v++) {
    for (const Vec3 &p : edges[v]) {
      Vec2 z = Vec2::Constant(-1.0); // Out of the image, a tile of its own
      camera->project(tf_point(T, p), z);
      tiles[v].push_back(tile_of(v, z));
    }
  }

  // Refit from the result with the tiles drawn with replacement
  const int n_tiles = tile_ids.size();
  std::vector<Vec6> samples(bootstrap, Vec6::Zero());
#pragma omp parallel for schedule(dynamic)
  for (int b = 0; b < bootstrap; b++) {
    std::mt19937 gen(b);
    std::uniform_int_distribution<int> draw(0, n_tiles - 1);
    std::vector<int> counts(n_tiles, 0);
    for (int k = 0; k < n_tiles; k++) {
      counts[draw(gen)]++;
    }
    Vec6 dx_b = Vec6::Zero();
    ceres::Problem problem_b;
    build(problem_b, extrinsic, dx_b, &tiles, &counts);
    ceres::Solver::Options options;
    options.max_num_iterations = 50;
    options.linear_solver_type = ceres::DENSE_QR;
    options.logging_type = ceres::SILENT;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem_b, &summary);
    samples[b] = dx_b;
  }

  // Their covariance
  Vec6 mean = Vec6::Zero();
  for (const Vec6 &d : samples) {
    mean += d / bootstrap;
  }
  covariance.setZero();
  for (const Vec6 &d : samples) {
    covariance += (d - mean) * (d - mean).transpose() / (bootstrap - 1.0);
  }
  sigma = covariance.diagonal().cwiseSqrt();
  return {};
}

////////////////////////////////////////////////////////////////////////////////
// SOLVE METHODS                                                              //
////////////////////////////////////////////////////////////////////////////////

Status CalibCameraLidar::solve() {
  if (camera == nullptr) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No camera added!");
  }
  if (views.empty()) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No views added!");
  }
  if (verbose) {
    printf("CalibCameraLidar: %s\n", method().c_str());
  }
  RETURN_IF_ERROR(initial_guess());
  RETURN_IF_ERROR(refine_edges());
  return {};
}

} // namespace cartesian
