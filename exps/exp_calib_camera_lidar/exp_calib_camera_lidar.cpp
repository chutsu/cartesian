/**
 * Camera-LiDAR calibration without a target, on real data
 *
 * Two modes, by the config:
 *
 * - The benchmark, an experiment config with `datasets`, see config.yaml:
 *   each method of `methods` calibrates each dataset from `num_starts`
 *   random starts about its reference extrinsic, within `max_rotation` and
 *   `max_translation`, the error of each result from the reference, the NID
 *   after the initial guess and at the result, and the time of the solve
 *   written to `results.csv` of `output_dir`, for make_report.py. The views
 *   of a dataset are loaded once.
 * - One calibration, a dataset config, with the options below.
 *
 * Calibrates the extrinsic T_CL of a LiDAR with `CalibCameraLidarExp`, the
 * library's `CalibCameraLidar` with more refinements, from a config of the
 * camera `cam0`, the guess `lidar0.extrinsic`, and the views in
 * `<data_path>/cam0/data/<ts>.png` and `lidar0/data/<ts>.pcd`. Prints the
 * progress, the result, its change from the guess, and the NID at the guess
 * and at the result, to compare the methods.
 *
 * The method is an initial guess and a refinement, see `CalibCameraLidarExp`:
 *
 * - --init features: the guess improved by matching features, the default,
 *   with OpenCV's ONNX models of ALIKED and LightGlue given by --models, e.g.
 *   aliked-n16rot-top1k-640.onnx and aliked_lightglue.onnx, with
 *   --search-axes also from the rotations of the axes
 * - --init guess: the guess as it is
 * - --search: the rotation of the guess searched by NID, its translation
 *   kept, for a guess of the translation only
 * - --refine edges: least squares on the edges, the default, and the
 *   uncertainty with --bootstrap, of n refits
 * - --refine nid: on the NID, with L-BFGS, or with --nelder-mead the simplex
 *   method
 * - --refine ngf: least squares on the normalized gradient fields
 *
 * With --jackknife, calibrates again without each view, for the spread of
 * the extrinsic, its standard deviation.
 * With --viz, logs each view to rerun: its image with the LiDAR points drawn
 * on it, colored by intensity, and the points in 3D, at the guess, after the
 * feature matching and at the result, and the whole scans in 3D, see `Logger`
 * for the viewer.
 *
 * Usage: exp_calib_camera_lidar <experiment config.yaml>
 *        exp_calib_camera_lidar <dataset config.yaml>
 *        [--init features|guess] [--search] [--refine edges|nid|ngf]
 *        [--models <aliked.onnx> <lightglue.onnx>] [--search-axes]
 *        [--nelder-mead] [--bootstrap <n>] [--jackknife]
 *        [--viz]
 *
 * For example, features + edges, the default, and guess + NID:
 *
 *     exp_calib_camera_lidar config.yaml --bootstrap 30 \
 *         --models aliked-n16rot-top1k-640.onnx aliked_lightglue.onnx
 *     exp_calib_camera_lidar config.yaml --init guess --refine nid
 */
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "core/Colormap.hpp"
#include "core/Geometry.hpp"
#include "core/LinearAlgebra.hpp"
#include "core/Logger.hpp"
#include "core/Transform.hpp"
#include "core/YamlConfig.hpp"

#include "CalibCameraLidarExp.hpp"

using namespace cartesian;

/** The tangent of T about T_ref, [dr, dalpha] [m, rad] */
static Vec6 tangent(const Mat4 &T_ref, const Mat4 &T) {
  const Mat3 dC = tf_rot(T_ref).transpose() * tf_rot(T);
  const Eigen::AngleAxisd aa{dC};
  Vec6 d;
  d << tf_trans(T) - tf_trans(T_ref), aa.angle() * aa.axis();
  return d;
}

/**
 * Log the views of `calib` to rerun at the extrinsic `T_CL`, under `stage`:
 * the image of each view with its visible LiDAR points drawn on it, colored
 * by intensity, at most 200k, and the points in the frame of the camera
 */
static void log_views(Logger &logger,
                      const CalibCameraLidarExp &calib,
                      const std::string &stage,
                      const Vec7 &T_CL) {
  if (logger.active == false) {
    return;
  }
  const auto &camera = *calib.camera;
  const Mat4 T = tf(T_CL);
  for (size_t v = 0; v < calib.views.size(); v++) {
    const auto &view = calib.views[v];
    const std::string topic = "view" + std::to_string(v) + "/" + stage;
    cv::Mat image;
    view.image.convertTo(image, CV_8U, 255.0);
    logger.log_image(topic, 0, image);

    // The visible points, their pixels and colors
    const auto visible = render_lidar(camera, T, view.points);
    const size_t k = visible.size() / 200000 + 1;
    std::vector<rerun::Position2D> pixels;
    std::vector<rerun::Color> colors;
    std::vector<Vec3> points;
    std::vector<Vec3i> rgbs;
    for (size_t j = 0; j < visible.size(); j += k) {
      const int i = visible[j];
      const Vec3 p_C = tf_point(T, view.points[i]);
      Vec2 z;
      if (camera.project(p_C, z) != 0) {
        continue;
      }
      const Vec3i c = colormap::turbo(view.intensities[i]);
      pixels.emplace_back(z.x(), z.y());
      colors.emplace_back(c.x(), c.y(), c.z());
      points.push_back(p_C);
      rgbs.push_back(c);
    }
    const auto radius = rerun::Radius::ui_points(1.5f);
    auto pts = rerun::Points2D(pixels).with_colors(colors);
    logger.rec->log(topic + "/points", std::move(pts).with_radii(radius));
    const std::vector<double> radii(points.size(), 0.01);
    const std::string cloud = "3d/" + stage + "/view" + std::to_string(v);
    logger.log_points(cloud, points, rgbs, radii);
  }
}

/**
 * Log the whole scan of each view of `calib` to rerun, every point colored by
 * intensity, at most 500k, in the frame of the camera at the extrinsic `T_CL`
 */
static void log_scans(Logger &logger,
                      const CalibCameraLidarExp &calib,
                      const Vec7 &T_CL) {
  if (logger.active == false) {
    return;
  }
  const Mat4 T = tf(T_CL);
  for (size_t v = 0; v < calib.views.size(); v++) {
    const auto &view = calib.views[v];
    const size_t k = view.points.size() / 500000 + 1;
    std::vector<Vec3> points;
    std::vector<Vec3i> rgbs;
    for (size_t i = 0; i < view.points.size(); i += k) {
      points.push_back(tf_point(T, view.points[i]));
      rgbs.push_back(colormap::turbo(view.intensities[i]));
    }
    const std::vector<double> radii(points.size(), 0.01);
    const std::string topic = "3d/scan/view" + std::to_string(v);
    logger.log_points(topic, points, rgbs, radii);
  }
}

/** Calibrate without each view of `calib`, the spread of the extrinsic */
static int jackknife(const CalibCameraLidarExp &calib, const Mat4 &T_CL) {
  const int n = calib.views.size();
  std::vector<Vec6> deltas;
  printf("\n# view left out, dr [mm], dalpha [deg]\n");
  for (int k = 0; k < n; k++) {
    CalibCameraLidarExp without = calib;
    without.verbose = false;
    without.views.erase(without.views.begin() + k);
    const Status solved = without.solve();
    if (solved.ok() == false) {
      printf("%d: %s\n", k, solved.error.c_str());
      continue;
    }
    const Vec6 d = tangent(T_CL, tf(without.extrinsic));
    deltas.push_back(d);
    const std::string dr = vec2str(Vec3{1000.0 * d.head<3>()}, false);
    const std::string da = vec2str(rad2deg(Vec3{d.tail<3>()}), false);
    printf("%d: %s %s\n", k, dr.c_str(), da.c_str());
  }

  // The jackknife standard deviation, sqrt((m - 1) / m * sum (d - mean)^2)
  const int m = deltas.size();
  Vec6 mean = Vec6::Zero();
  for (const auto &d : deltas) {
    mean += d / m;
  }
  Vec6 var = Vec6::Zero();
  for (const auto &d : deltas) {
    var += (d - mean).cwiseProduct(d - mean) * (m - 1.0) / m;
  }
  const Vec6 std = var.cwiseSqrt();
  const std::string r = vec2str(Vec3{1000.0 * std.head<3>()});
  const std::string alpha = vec2str(rad2deg(Vec3{std.tail<3>()}));
  printf("jackknife std: r [mm] %s, ", r.c_str());
  printf("alpha [deg] %s\n", alpha.c_str());
  return 0;
}

/**
 * The settings of a method of the benchmark from its name, e.g. "features +
 * edges", "guess + NID" or "features + NGF", false if it is not one
 */
static bool set_method(const std::string &name, CalibCameraLidarExp &calib) {
  using Init = CalibCameraLidar::Init;
  using Refine = CalibCameraLidarExp::Refine;
  const auto plus = name.find(" + ");
  if (plus == std::string::npos) {
    return false;
  }
  const std::string init = name.substr(0, plus);
  const std::string refine = name.substr(plus + 3);
  if (init != "features" && init != "guess") {
    return false;
  }
  if (refine != "edges" && refine != "NID" && refine != "NGF") {
    return false;
  }
  calib.init = (init == "guess") ? Init::GUESS : Init::FEATURES;
  calib.refine = (refine == "NID") ? Refine::NID : Refine::EDGES;
  calib.refine = (refine == "NGF") ? Refine::NGF : calib.refine;
  return true;
}

/** A random start about `T_ref`, its rotation and translation uniform */
static Mat4 random_start(const Mat4 &T_ref,
                         const double max_rotation,
                         const double max_translation,
                         std::mt19937 &gen) {
  std::uniform_real_distribution<double> uni(0.0, 1.0);
  std::normal_distribution<double> normal(0.0, 1.0);
  auto direction = [&]() {
    const Vec3 d{normal(gen), normal(gen), normal(gen)};
    return Vec3{d.normalized()};
  };
  const Vec3 axis = direction();
  const double angle = uni(gen) * max_rotation;
  const Vec3 dr = uni(gen) * max_translation * direction();
  const Mat3 dC = Eigen::AngleAxisd(angle, axis).toRotationMatrix();
  return tf(tf_rot(T_ref) * dC, tf_trans(T_ref) + dr);
}

/** The benchmark of an experiment config, see above */
static int benchmark(const YamlConfig &config) {
  // Settings
  fs::path output_dir;
  unsigned int seed = 0;
  int num_starts = 0;
  double max_rotation = 0.0;
  double max_translation = 0.0;
  std::string aliked;
  std::string lightglue;
  std::vector<std::string> methods;
  auto check = [](const Status &status) {
    if (status.ok() == false) {
      printf("%s\n", status.error.c_str());
      exit(-1);
    }
  };
  check(parse(config, "output_dir", output_dir));
  check(parse(config, "seed", seed));
  check(parse(config, "num_starts", num_starts));
  check(parse(config, "max_rotation", max_rotation));
  check(parse(config, "max_translation", max_translation));
  check(parse(config, "models.aliked", aliked));
  check(parse(config, "models.lightglue", lightglue));
  check(parse(config, "methods", methods));
  for (const auto &method : methods) {
    CalibCameraLidarExp calib;
    if (set_method(method, calib) == false) {
      printf("Unknown method [%s]!\n", method.c_str());
      return -1;
    }
  }

  fs::create_directories(output_dir);
  const fs::path csv_path = output_dir / "results.csv";
  FILE *csv = fopen(csv_path.c_str(), "w");
  fprintf(csv, "dataset,method,start,start_r_mm,start_rot_deg,ok,");
  fprintf(csv, "r_mm,rot_deg,dx_mm,dy_mm,dz_mm,nid_guess,nid_result,");
  fprintf(csv, "time_s\n");

  for (const auto &node : config.root["datasets"]) {
    // The dataset, its views loaded once, and its reference
    const std::string name = node.first.as<std::string>();
    const std::string key = "datasets." + name;
    fs::path dataset_config;
    Vec7 reference;
    check(parse(config, key + ".config", dataset_config));
    check(parse(config, key + ".reference", reference));
    CalibCameraLidarExp data;
    check(data.load(dataset_config.string()));
    data.aliked_model = aliked;
    data.lightglue_model = lightglue;
    const Mat4 T_ref = tf(reference);
    printf("%s: %zu views\n", name.c_str(), data.views.size());

    // The same starts for every method
    std::mt19937 gen(seed);
    std::vector<Mat4> starts;
    const double max_rot = deg2rad(max_rotation);
    for (int k = 0; k < num_starts; k++) {
      starts.push_back(random_start(T_ref, max_rot, max_translation, gen));
    }

    for (const auto &method : methods) {
      for (int k = 0; k < num_starts; k++) {
        CalibCameraLidarExp calib = data;
        set_method(method, calib);
        calib.extrinsic = tf_vec(starts[k]);
        const auto t0 = std::chrono::steady_clock::now();
        const Status solved = calib.solve();
        const auto t1 = std::chrono::steady_clock::now();
        const double time = std::chrono::duration<double>(t1 - t0).count();

        // The errors from the reference, of the start and of the result
        const Vec6 d0 = tangent(T_ref, starts[k]);
        const Vec6 d = tangent(T_ref, tf(calib.extrinsic));
        const double r0 = 1000.0 * d0.head<3>().norm();
        const double a0 = rad2deg(d0.tail<3>().norm());
        const Vec3 dr = 1000.0 * d.head<3>();
        const double a = rad2deg(d.tail<3>().norm());
        const int ok = solved.ok() ? 1 : 0;
        const char *m = method.c_str();
        fprintf(csv, "%s,%s,%d,%.3f,%.4f,%d,", name.c_str(), m, k, r0, a0, ok);
        fprintf(csv, "%.3f,%.4f,", dr.norm(), a);
        fprintf(csv, "%.3f,%.3f,%.3f,", dr.x(), dr.y(), dr.z());
        fprintf(csv, "%.6f,%.6f,", calib.initial_nid, calib.final_nid);
        fprintf(csv, "%.2f\n", time);
        fflush(csv);
        const char *result = ok ? "ok" : solved.error.c_str();
        printf("%s %s %2d: %s, ", name.c_str(), m, k, result);
        printf("start %5.1f mm %.2f deg -> ", r0, a0);
        printf("%6.1f mm %.3f deg, %.0f s\n", dr.norm(), a, time);
      }
    }
  }
  fclose(csv);
  printf("\nresults: %s\n", csv_path.c_str());
  return 0;
}

/** Print the usage */
static void usage(const char *exe) {
  printf("Usage: %s <config.yaml>\n", exe);
  printf("       [--init features|guess] [--search]\n");
  printf("       [--refine edges|nid|ngf]\n");
  printf("       [--models <aliked.onnx> <lightglue.onnx>] [--search-axes]\n");
  printf("       [--nelder-mead] [--bootstrap <n>]\n");
  printf("       [--jackknife] [--viz]\n");
}

int main(int argc, char *argv[]) {
  // The benchmark, of an experiment config
  if (argc == 2) {
    const auto config = YamlConfig::load(argv[1]);
    if (config.ok() && yaml_has_key(*config, "datasets")) {
      return benchmark(*config);
    }
  }

  using Init = CalibCameraLidar::Init;
  using Refine = CalibCameraLidarExp::Refine;
  CalibCameraLidarExp calib;
  calib.verbose = true;
  bool jack = false;
  bool viz = false;
  bool ok = (argc >= 2);
  for (int i = 2; i < argc && ok; i++) {
    const std::string arg = argv[i];
    const bool has_value = (i + 1 < argc);
    if (arg == "--init" && has_value) {
      const std::string v = argv[++i];
      ok = (v == "features" || v == "guess");
      calib.init = (v == "guess") ? Init::GUESS : Init::FEATURES;
    } else if (arg == "--search") {
      calib.search = true;
    } else if (arg == "--refine" && has_value) {
      const std::string v = argv[++i];
      ok = (v == "edges" || v == "nid" || v == "ngf");
      calib.refine = (v == "nid") ? Refine::NID : Refine::EDGES;
      calib.refine = (v == "ngf") ? Refine::NGF : calib.refine;
    } else if (arg == "--models" && i + 2 < argc) {
      calib.aliked_model = argv[++i];
      calib.lightglue_model = argv[++i];
    } else if (arg == "--search-axes") {
      calib.search_axes = true;
    } else if (arg == "--nelder-mead") {
      calib.use_gradient = false;
    } else if (arg == "--bootstrap" && has_value) {
      calib.bootstrap = std::stoi(argv[++i]);
    } else if (arg == "--jackknife") {
      jack = true;
    } else if (arg == "--viz") {
      viz = true;
    } else {
      ok = false;
    }
  }
  if (calib.init == Init::FEATURES && calib.aliked_model.empty()) {
    printf("--init features, the default, needs --models\n");
    ok = false;
  }
  if (ok == false) {
    usage(argv[0]);
    return -1;
  }
  printf("method: %s\n", calib.method().c_str());

  const Status loaded = calib.load(argv[1]);
  if (loaded.ok() == false) {
    printf("%s\n", loaded.error.c_str());
    return -1;
  }
  printf("views: %zu\n", calib.views.size());

  const Vec7 guess = calib.extrinsic;
  // The recording named after the config, its directory and its name
  const fs::path config{argv[1]};
  const fs::path dir = config.parent_path().filename();
  const std::string name = (dir / config.stem()).string();
  Logger logger{"exp_calib_camera_lidar", name};
  logger.active &= viz;
  log_scans(logger, calib, guess);
  log_views(logger, calib, "guess", guess);

  // With --viz, the feature matching first, on its own, to log its result
  CalibCameraLidarExp solver = calib;
  if (viz && calib.init == Init::FEATURES) {
    const Status matched = solver.match_features();
    if (matched.ok() == false) {
      printf("%s\n", matched.error.c_str());
      return -1;
    }
    log_views(logger, solver, "features", solver.extrinsic);
    solver.init = Init::GUESS;
  }
  const Status solved = solver.solve();
  if (solved.ok() == false) {
    printf("%s\n", solved.error.c_str());
    return -1;
  }
  calib.extrinsic = solver.extrinsic;
  calib.initial_nid = solver.initial_nid;
  calib.final_nid = solver.final_nid;
  log_views(logger, calib, "result", calib.extrinsic);

  // The result, its change from the guess, and T_LC
  const Mat4 T_CL = tf(calib.extrinsic);
  const Mat4 dT = tf_inv(tf(guess)) * T_CL;
  const double dr = tf_trans(dT).norm();
  const double dalpha = rad2deg(Eigen::AngleAxisd(tf_rot(dT)).angle());
  printf("nid: %.5f -> %.5f\n", calib.initial_nid, calib.final_nid);
  printf("T_CL: %s\n", vec2str(calib.extrinsic).c_str());
  printf("T_LC: %s\n", vec2str(tf_vec(tf_inv(T_CL))).c_str());
  printf("from the guess: %.4f m, %.3f deg\n", dr, dalpha);
  if (calib.refine != Refine::NID) {
    const std::string r = vec2str(Vec3{1000.0 * solver.sigma.head<3>()});
    const std::string a = vec2str(rad2deg(Vec3{solver.sigma.tail<3>()}));
    printf("sigma: r [mm] %s, alpha [deg] %s\n", r.c_str(), a.c_str());
  }
  if (jack) {
    CalibCameraLidarExp from_guess = calib;
    from_guess.extrinsic = guess;
    return jackknife(from_guess, T_CL);
  }
  return 0;
}
