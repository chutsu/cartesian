/**
 * Camera-LiDAR calibration on real data
 *
 * Calibrates the extrinsic of a LiDAR with `CalibCameraLidar`, from a config
 * of the camera calibration with a `lidar0`, see `CalibCameraLidar`. Every
 * image is a view, for data of still snapshots of the target. Prints the
 * extrinsic and its uncertainty, how well the target points of each view fit
 * the plane of the target, and draws the LiDAR points on the image of the
 * first view, colored by their range, to check the extrinsic by eye.
 *
 * With --jackknife, calibrates again without each view, for the spread of
 * the extrinsic, its standard deviation, to check the estimated uncertainty,
 * and the fit of the view left out to the extrinsic without it: the plane
 * rms, and how far its edge points are out of each side of the board.
 *
 * Usage: exp_calib_camera_lidar <config.yaml> <output_dir> [options]
 *        exp_calib_camera_lidar <config.yaml> --jackknife [options]
 *
 * Options: --camera-sigma <px>, the noise of the target points in the images,
 * --max-points <n>, the most target points of a view in the LiDAR,
 * --reweight, to estimate the noise of each sensor from its residuals, the
 * noise of --camera-sigma is only the initial one then, and --outliers <k>,
 * to remove the residuals beyond k times their noise before the covariance.
 */
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "calib/CalibCameraLidar.hpp"
#include "core/DataType.hpp"
#include "core/Geometry.hpp"
#include "core/LinearAlgebra.hpp"
#include "core/Macros.hpp"
#include "core/Transform.hpp"
#include "lidar/LidarTarget.hpp"

using namespace cartesian;

/** Draw the points of `scan` on `image` with the extrinsic T_C0L */
static void draw_points(const CalibCameraLidar &calib,
                        const LidarScan &scan,
                        const Mat4 &T_C0L,
                        cv::Mat &image) {
  const auto &camera = calib.camera_geometries.at(0);
  const Mat4 T_C0L_inv = tf_inv(tf(camera->extrinsic)) * T_C0L;
  for (size_t i = 0; i < scan.points.size(); i += 4) {
    const Vec3 p_C = tf_point(T_C0L_inv, scan.points[i]);
    Vec2 z;
    const auto &model = camera->camera_model;
    if (model->project(camera->resolution, camera->intrinsic, p_C, z) != 0) {
      continue;
    }
    const double range = p_C.norm();
    const double hue = std::fmod(range / 8.0, 1.0) * 180.0;
    cv::Mat hsv(1, 1, CV_8UC3, cv::Scalar(hue, 255, 255));
    cv::Mat bgr;
    cv::cvtColor(hsv, bgr, cv::COLOR_HSV2BGR);
    const auto c = bgr.at<cv::Vec3b>(0, 0);
    cv::circle(image, cv::Point(z.x(), z.y()), 1, cv::Scalar(c[0], c[1], c[2]));
  }
}

/** Settings of the calibration, from the options of the command line */
struct Options {
  double camera_sigma = 1.0; ///< --camera-sigma <px>
  int max_points = 0;        ///< --max-points <n>
  bool reweight = false;     ///< --reweight
  double outliers = 0.0;     ///< --outliers <k>, in noise

  /** Parse the options from `argv[first]` on, false if one is unknown */
  bool parse(const int argc, char *argv[], const int first) {
    for (int i = first; i < argc; i++) {
      const std::string arg = argv[i];
      const bool has_value = (i + 1 < argc);
      if (arg == "--reweight") {
        reweight = true;
      } else if (arg == "--camera-sigma" && has_value) {
        camera_sigma = std::stod(argv[++i]);
      } else if (arg == "--max-points" && has_value) {
        max_points = std::stoi(argv[++i]);
      } else if (arg == "--outliers" && has_value) {
        outliers = std::stod(argv[++i]);
      } else {
        return false;
      }
    }
    return true;
  }

  /** Apply the settings to `calib` */
  void apply(CalibCameraLidar &calib) const {
    calib.still_duration = 0.0;
    calib.camera_sigma = camera_sigma;
    calib.max_view_points = max_points;
    calib.reweight = reweight;
    calib.outlier_threshold = outliers;
  }
};

static Options options;

/** Print the standard deviations `sigma`, [dr, dalpha] [m, rad] */
static void print_sigma(const char *name, const VecX &sigma) {
  const std::string r = vec2str(1000.0 * sigma.head<3>());
  const std::string alpha = vec2str(rad2deg(Vec3{sigma.tail<3>()}));
  printf("%s: r [mm] %s, alpha [deg] %s\n", name, r.c_str(), alpha.c_str());
}

/** The tangent of T_C0L about T_ref, [dr, dalpha] [m, rad] */
static Vec6 tangent(const Mat4 &T_ref, const Mat4 &T_C0L) {
  const Mat3 dC = tf_rot(T_ref).transpose() * tf_rot(T_C0L);
  const Eigen::AngleAxisd aa{dC};
  Vec6 d;
  d << tf_trans(T_C0L) - tf_trans(T_ref), aa.angle() * aa.axis();
  return d;
}

/**
 * Set up `calib` with the cameras, targets, boards, LiDAR guess and the
 * measurements of `data`, of the timestamps but `skip`
 */
static void setup(const CalibCameraLidar &data,
                  const timestamp_t skip,
                  CalibCameraLidar &calib) {
  options.apply(calib);
  for (const auto &[camera_id, c] : data.camera_geometries) {
    const auto model = c->camera_model->type();
    const auto &res = c->resolution;
    const auto &ext = c->extrinsic;
    const auto &in = c->intrinsic;
    const Status added = calib.add_camera(camera_id, model, res, in, ext);
    FATAL_ASSERT(added.ok(), "%s", added.error.c_str());
  }
  for (const auto &[target_id, config] : data.target_configs) {
    calib.add_target(*config, data.target_geometries.at(target_id)->extrinsic);
  }
  calib.boards = data.boards;
  for (const auto &[lidar_id, lidar] : data.lidar_geometries) {
    calib.add_lidar(lidar_id, lidar->extrinsic);
  }
  for (const auto &[camera_id, measurements] : data.camera_data) {
    for (const auto &[ts, targets] : measurements) {
      for (const auto &[_, target] : targets) {
        if (ts != skip) {
          calib.add_camera_measurement(ts, camera_id, target);
        }
      }
    }
  }
  for (const auto &[lidar_id, scans] : data.lidar_data) {
    for (const auto &[ts, scan] : scans) {
      if (ts != skip) {
        calib.add_lidar_measurement(lidar_id, scan);
      }
    }
  }
}

/**
 * The fit of the view `ts` of `data` to the extrinsic T_C0L: the rms of the
 * distances of its target points to the plane of the target [m], and the
 * mean signed distance of its edge points out of each side of the board [m]
 */
static std::pair<double, Vec4> view_fit(CalibCameraLidar &data,
                                        const timestamp_t ts,
                                        const Mat4 &T_C0L) {
  const auto viewsets = data.get_viewsets();
  const auto T_C0T = data.estimate_view_pose(viewsets.at(ts));
  FATAL_ASSERT(T_C0T.ok(), "%s", T_C0T.status.error.c_str());
  const Mat4 T_LT = tf_inv(T_C0L) * *T_C0T;

  // The target points, within `target_margin` of the target
  const auto &target = data.target_geometries.at(0);
  Vec2 min_xy = Vec2::Constant(1e9);
  Vec2 max_xy = -min_xy;
  for (const auto &[_, p] : target->points) {
    min_xy = min_xy.cwiseMin(p.head<2>());
    max_xy = max_xy.cwiseMax(p.head<2>());
  }
  const auto &scan = data.lidar_data.at(0).at(ts);
  const double margin = data.target_margin;
  const double th = data.plane_threshold;
  const auto &pts = scan->points;
  const auto &min = min_xy;
  const auto &max = max_xy;
  const auto ids = lidar_target_points(pts, T_LT, min, max, margin, th);
  if (ids.ok() == false) {
    return {-1.0, Vec4::Zero()};
  }

  // The distances to the plane, and of the edge points out of the board
  const Mat4 T_TL = tf_inv(T_LT);
  std::vector<Vec3> points;
  double sq = 0.0;
  for (const int i : *ids) {
    points.push_back(scan->points[i]);
    const double z = tf_point(T_TL, scan->points[i]).z();
    sq += z * z;
  }
  const auto &[b_min, b_max] = data.boards.at(0);
  const Vec4 out_of{-b_min.x(), b_max.x(), -b_min.y(), b_max.y()};
  const auto edges = lidar_target_edges(points, T_LT, data.edge_bin);
  Vec4 mean_out = Vec4::Zero();
  for (int side = 0; side < 4; side++) {
    const int axis = (side < 2) ? 0 : 1;
    const double sign = (side % 2 == 0) ? -1.0 : 1.0;
    for (const int i : edges[side]) {
      const Vec3 p_T = tf_point(T_TL, points[i]);
      mean_out(side) += sign * p_T(axis) - out_of(side);
    }
    mean_out(side) /= std::max<size_t>(edges[side].size(), 1);
  }
  return {std::sqrt(sq / points.size()), mean_out};
}

/**
 * Jackknife, leave one view out: the spread of the extrinsics without each
 * view, the standard deviation of the extrinsic, and the fit of each view
 * left out to the extrinsic without it
 */
static int jackknife(const std::string &config_path) {
  CalibCameraLidar data;
  data.still_duration = 0.0;
  const Status loaded = data.load(config_path);
  if (loaded.ok() == false) {
    printf("%s\n", loaded.error.c_str());
    return -1;
  }

  // The extrinsic of all the views
  CalibCameraLidar full;
  setup(data, -1, full);
  const Status solved = full.solve();
  FATAL_ASSERT(solved.ok(), "%s", solved.error.c_str());
  const Mat4 T_full = tf(full.lidar_geometries.at(0)->extrinsic);
  const VecX sigma = full.summary.get_sigma("lidar0");

  // Without each view
  printf("# view, dr [mm], dalpha [deg], held out: plane rms [mm], ");
  printf("edge out of x_min x_max y_min y_max [mm]\n");
  std::vector<Vec6> deltas;
  for (const auto &[ts, _] : data.camera_data.at(0)) {
    CalibCameraLidar calib;
    setup(data, ts, calib);
    const Status status = calib.solve();
    if (status.ok() == false) {
      printf("%ld: %s\n", ts, status.error.c_str());
      continue;
    }
    const Mat4 T_C0L = tf(calib.lidar_geometries.at(0)->extrinsic);
    const Vec6 d = tangent(T_full, T_C0L);
    deltas.push_back(d);
    const auto [rms, out] = view_fit(data, ts, T_C0L);
    const Vec3 dr = 1000.0 * d.head<3>();
    const Vec3 da = rad2deg(Vec3{d.tail<3>()});
    const std::string dr_str = vec2str(dr, false);
    const std::string da_str = vec2str(da, false);
    const std::string out_str = vec2str(1000.0 * out, false);
    printf("%2ld: %s %s ", ts / 1000000000, dr_str.c_str(), da_str.c_str());
    printf("%6.2f %s\n", 1000.0 * rms, out_str.c_str());
  }

  // The jackknife standard deviation, sqrt((n - 1) / n * sum (d - mean)^2)
  const int n = deltas.size();
  Vec6 mean = Vec6::Zero();
  for (const auto &d : deltas) {
    mean += d / n;
  }
  Vec6 var = Vec6::Zero();
  for (const auto &d : deltas) {
    var += (d - mean).cwiseProduct(d - mean) * (n - 1.0) / n;
  }
  const Vec6 std = var.cwiseSqrt();
  const std::string ext = vec2str(full.lidar_geometries.at(0)->extrinsic);
  printf("\nextrinsic: %s\n", ext.c_str());
  print_sigma("jackknife std", std);
  print_sigma("estimated sigma", sigma);

  printf("views used: %zu\n", full.lidar_views.at(0).size());
  return 0;
}

int main(int argc, char *argv[]) {
  if (argc < 3 || options.parse(argc, argv, 3) == false) {
    printf("Usage: %s <config.yaml> <output_dir> [options]\n", argv[0]);
    printf("       %s <config.yaml> --jackknife [options]\n", argv[0]);
    printf("Options: --camera-sigma <px> --max-points <n> ");
    printf("--reweight --outliers <k>\n");
    return -1;
  }
  if (std::string(argv[2]) == "--jackknife") {
    return jackknife(argv[1]);
  }
  const std::string config_path = argv[1];
  const fs::path output_dir = argv[2];
  fs::create_directories(output_dir);

  // Load and calibrate, every image is a view
  CalibCameraLidar calib;
  options.apply(calib);
  const Status loaded = calib.load(config_path);
  if (loaded.ok() == false) {
    printf("%s\n", loaded.error.c_str());
    return -1;
  }
  const Vec7 guess = calib.lidar_geometries.at(0)->extrinsic;
  const Status solved = calib.solve();
  if (solved.ok() == false) {
    printf("%s\n", solved.error.c_str());
    return -1;
  }

  // The extrinsic, its change from the guess and its uncertainty
  const Mat4 T_C0L = tf(calib.lidar_geometries.at(0)->extrinsic);
  const Mat4 dT = tf_inv(tf(guess)) * T_C0L;
  const VecX sigma = calib.summary.get_sigma("lidar0");
  calib.summary.print(stdout);
  calib.print_lidar_geometries(stdout, true);
  printf("T_C0L:\n%s\n", mat2str(T_C0L).c_str());
  const Vec3 rpy = rad2deg(quat2euler(tf_quat(T_C0L)));
  printf("rpy [deg]: %s\n", vec2str(rpy).c_str());
  const double dr = tf_trans(dT).norm();
  const double dalpha = rad2deg(Eigen::AngleAxisd(tf_rot(dT)).angle());
  printf("from the guess: %.4f m, %.3f deg\n", dr, dalpha);
  print_sigma("sigma", sigma);

  // The noise estimated of each sensor
  for (const auto &[camera_id, camera_sigma] : calib.camera_sigmas) {
    printf("cam%d noise: %.3f px\n", camera_id, camera_sigma);
  }
  for (const auto &[lidar_id, lidar_sigma] : calib.lidar_sigmas) {
    printf("lidar%d noise: %.2f mm\n", lidar_id, 1000.0 * lidar_sigma);
  }
  for (const auto &[lidar_id, edge_scale] : calib.edge_scales) {
    printf("lidar%d edge noise scale: %.3f\n", lidar_id, edge_scale);
  }

  // The fit of the target points of each view to the plane of the target
  printf("\n# view, num points, plane rms [mm]\n");
  std::map<timestamp_t, std::pair<int, double>> views;
  for (const auto &factor : calib.lidar_factors.at(0)) {
    double r = 0.0;
    factor->eval(factor->param_ptrs.data(), &r);
    for (const auto &[ts, pose] : calib.poses) {
      if (factor->param_ptrs[0] == pose.data()) {
        views[ts].first++;
        views[ts].second += factor->distance * factor->distance;
      }
    }
  }
  for (const auto &[ts, view] : views) {
    const double rms = std::sqrt(view.second / view.first);
    printf("%ld, %d, %.2f\n", ts, view.first, 1000.0 * rms);
  }
  printf("views: %zu of %zu images\n", views.size(), calib.timestamps.size());
  const auto &edges = calib.edge_factors;
  const size_t num_edges = edges.count(0) ? edges.at(0).size() : 0;
  printf("edge points: %zu\n", num_edges);
  printf("outliers removed: %d\n", calib.num_outliers);

  // The LiDAR points on the image of the first view
  const timestamp_t ts = calib.poses.begin()->first;
  const fs::path image_dir = calib.data_path / "cam0" / "data";
  const fs::path image_path = image_dir / (std::to_string(ts) + ".png");
  cv::Mat image = cv::imread(image_path.string());
  const auto scan = calib.get_view_scan(0, ts);
  draw_points(calib, *scan, T_C0L, image);
  const fs::path out = output_dir / ("points_" + std::to_string(ts) + ".png");
  cv::imwrite(out.string(), image);
  printf("saved [%s]\n", out.c_str());

  return 0;
}
