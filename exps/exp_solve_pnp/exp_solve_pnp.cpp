/**
 * SolvePnp experiment
 *
 * How accurate, reliable and fast are the three methods of `SolvePnp`:
 * OpenCV's solvePnP on the keypoints undistorted to a pinhole camera, and
 * Ceres and a Levenberg-Marquardt of Eigen on the reprojection errors through
 * the camera model, for cameras of fields of view of 90 - 180 degrees and
 * different amounts of keypoint noise.
 *
 * A planar grid of points is placed at random poses in front of each camera,
 * the whole grid in the image, its keypoints projected with the camera model
 * and Gaussian noise added, so the true pose is known exactly. Each method
 * estimates the pose from the same keypoints. The errors and run times of
 * every estimate are written to `results.csv` of `output_dir`, and a summary
 * by camera, noise and method is printed.
 *
 * Settings are read from a YAML file, see config.yaml.
 *
 * Usage: exp_solve_pnp <config.yaml>
 */
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "calib/SolvePnp.hpp"
#include "core/Geometry.hpp"
#include "core/Transform.hpp"
#include "core/YamlConfig.hpp"
#include "sim/SimCamera.hpp"
#include "sim/SimPoseSampling.hpp"

using namespace cartesian;

/******************************************************************************
 * SETTINGS
 *****************************************************************************/

struct Settings {
  // General
  fs::path output_dir;
  int num_poses = 0;
  unsigned int seed = 0;

  // Target
  int rows = 0;
  int cols = 0;
  double spacing = 0.0;

  // Cameras
  std::vector<std::string> models;
  std::vector<double> fovs;
  double xi = 1.0;
  std::vector<double> bc4_dist;

  // Noise and poses
  std::vector<double> noise;
  double min_dist = 0.0;
  double max_dist = 0.0;
  double max_tilt = 0.0;

  // Failure
  double max_rotation = 0.0;
  double max_translation = 0.0;

  /** Load the settings of a config file */
  Status load(const std::string &path) {
    ASSIGN_OR_RETURN(const YamlConfig config, YamlConfig::load(path));
    RETURN_IF_ERROR(parse(config, "output_dir", output_dir));
    RETURN_IF_ERROR(parse(config, "num_poses", num_poses));
    RETURN_IF_ERROR(parse(config, "seed", seed));
    RETURN_IF_ERROR(parse(config, "target.rows", rows));
    RETURN_IF_ERROR(parse(config, "target.cols", cols));
    RETURN_IF_ERROR(parse(config, "target.spacing", spacing));
    RETURN_IF_ERROR(parse(config, "cameras.models", models));
    RETURN_IF_ERROR(parse(config, "cameras.fovs", fovs));
    RETURN_IF_ERROR(parse(config, "cameras.xi", xi));
    const std::string bc4 = "cameras.brown_conrady4_dist";
    RETURN_IF_ERROR(parse(config, bc4, bc4_dist));
    RETURN_IF_ERROR(parse(config, "noise", noise));
    RETURN_IF_ERROR(parse(config, "poses.min_dist", min_dist));
    RETURN_IF_ERROR(parse(config, "poses.max_dist", max_dist));
    RETURN_IF_ERROR(parse(config, "poses.max_tilt", max_tilt));
    RETURN_IF_ERROR(parse(config, "failure.rotation", max_rotation));
    RETURN_IF_ERROR(parse(config, "failure.translation", max_translation));
    if (models.size() != fovs.size()) {
      return STATUS_ERROR(INVALID_ARGUMENT, "Models and fovs differ!");
    }
    if (bc4_dist.size() != 4) {
      return STATUS_ERROR(INVALID_ARGUMENT, "Not 4 BrownConrady4 params!");
    }
    return {};
  }
};

/******************************************************************************
 * EXPERIMENT
 *****************************************************************************/

/** An estimate of a method: ok, its errors [deg, m] and run time [us] */
struct Estimate {
  bool ok = false;
  double rotation = 0.0;
  double translation = 0.0;
  double time = 0.0;
};

/** The camera `i` of the settings */
static CameraGeometry make_camera(const Settings &s, const int i) {
  SimCamera sim;
  sim.fov = s.fovs[i];
  const std::string &model = s.models[i];
  if (model == "BrownConrady4") {
    const auto &d = s.bc4_dist;
    return sim.make_brown_conrady4(Vec4{d[0], d[1], d[2], d[3]});
  } else if (model == "KannalaBrandt4") {
    return sim.make_kannala_brandt4();
  } else if (model == "Mei4") {
    return sim.make_mei4(s.xi);
  }
  FATAL("Unsupported camera model [%s]!", model.c_str());
}

/** Estimate `T_CT` with `method`, its errors against the true `T_CT` */
static Estimate estimate(const CameraGeometry &camera,
                         const SolvePnp::Method method,
                         const Vec2s &keypoints,
                         const Vec3s &points,
                         const Mat4 &T_CT) {
  SolvePnp pnp{camera};
  pnp.method = method;
  Mat4 T_est;
  const auto start = std::chrono::steady_clock::now();
  const int status = pnp.estimate(keypoints, points, T_est);
  const auto stop = std::chrono::steady_clock::now();

  Estimate e;
  e.time = std::chrono::duration<double, std::micro>(stop - start).count();
  if (status != 0) {
    return e;
  }
  const Mat4 dT = tf_inv(T_CT) * T_est;
  e.ok = true;
  e.rotation = rad2deg(Eigen::AngleAxisd(tf_rot(dT)).angle());
  e.translation = tf_trans(dT).norm();
  return e;
}

/** The q-th quantile of `values`, 0 if there are none */
static double quantile(std::vector<double> values, const double q) {
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const size_t i = std::min<size_t>(q * values.size(), values.size() - 1);
  return values[i];
}

int main(int argc, char *argv[]) {
  if (argc != 2) {
    printf("Usage: %s <config.yaml>\n", argv[0]);
    return -1;
  }
  Settings s;
  const Status loaded = s.load(argv[1]);
  if (loaded.ok() == false) {
    printf("%s\n", loaded.error.c_str());
    return -1;
  }
  fs::create_directories(s.output_dir);
  const fs::path csv_path = s.output_dir / "results.csv";
  FILE *csv = fopen(csv_path.c_str(), "w");
  fprintf(csv, "camera,fov,noise,pose,method,ok,rotation_deg,");
  fprintf(csv, "translation_m,time_us\n");

  // The target, its points on the plane z = 0, and by id for the sampling
  Vec3s points;
  std::map<int, Vec3> point_map;
  for (int r = 0; r < s.rows; r++) {
    for (int c = 0; c < s.cols; c++) {
      const Vec3 p{s.spacing * c, s.spacing * r, 0.0};
      point_map[points.size()] = p;
      points.push_back(p);
    }
  }
  const double width = s.spacing * (s.cols - 1);
  const double height = s.spacing * (s.rows - 1);

  using Method = SolvePnp::Method;
  std::map<std::string, Method> methods;
  methods["opencv"] = Method::OPENCV;
  methods["ceres"] = Method::CERES;
  methods["eigen"] = Method::EIGEN;
  const char *head = "camera            fov noise method fails";
  const char *cols = "     rot50     rot90   trans50   trans90     time";
  const char *units = "                [deg]  [px]";
  const char *unit_cols = "      [deg]     [deg]      [mm]      [mm]     [us]";
  printf("%s %s\n%s %s\n", head, cols, units, unit_cols);

  for (size_t i = 0; i < s.models.size(); i++) {
    // The camera, and the poses of the target with all of it in the image
    const CameraGeometry camera = make_camera(s, i);
    SimPoseSampling sampling;
    sampling.seed = s.seed + i;
    sampling.num_poses = s.num_poses;
    sampling.min_dist = s.min_dist;
    sampling.max_dist = s.max_dist;
    sampling.max_tilt = s.max_tilt;
    const double theta = s.fovs[i] / 2.0;
    const auto &pm = point_map;
    const auto &w = width;
    const auto &h = height;
    auto &sp = sampling;
    const auto poses = sp.sample_poses_full_board(w, h, pm, camera, theta);

    for (const double noise : s.noise) {
      // The noise, its standard deviation positive for the distribution
      std::mt19937 gen(s.seed + i);
      std::normal_distribution<double> dist(0.0, std::max(noise, 1e-12));
      std::map<std::string, std::vector<Estimate>> results;
      for (size_t k = 0; k < poses.size(); k++) {
        // The noisy keypoints of the target at the pose
        const Mat4 T_CT = tf_inv(poses[k].T_TC);
        Vec2s keypoints;
        for (const Vec3 &p : points) {
          Vec2 z;
          camera.project(tf_point(T_CT, p), z);
          Vec2 n = Vec2::Zero();
          if (noise > 0.0) {
            n = Vec2{dist(gen), dist(gen)};
          }
          keypoints.push_back(z + n);
        }

        for (const auto &[name, method] : methods) {
          const auto e = estimate(camera, method, keypoints, points, T_CT);
          results[name].push_back(e);
          const char *model = s.models[i].c_str();
          const double fov = s.fovs[i];
          const char *m = name.c_str();
          fprintf(csv, "%s,%.0f,%.2f,%zu,%s,", model, fov, noise, k, m);
          const double r = e.rotation;
          const double t = e.translation;
          fprintf(csv, "%d,%.9g,%.9g,%.3f\n", e.ok, r, t, e.time);
        }
      }

      // The summary of each method, the errors of its estimates that did
      // not fail
      for (const auto &[name, estimates] : results) {
        std::vector<double> rot;
        std::vector<double> trans;
        std::vector<double> times;
        int fails = 0;
        for (const auto &e : estimates) {
          times.push_back(e.time);
          const bool bad_r = e.rotation > s.max_rotation;
          const bool bad_t = e.translation > s.max_translation;
          if (e.ok == false || bad_r || bad_t) {
            fails++;
            continue;
          }
          rot.push_back(e.rotation);
          trans.push_back(1000.0 * e.translation);
        }
        const char *model = s.models[i].c_str();
        const double fov = s.fovs[i];
        const char *m = name.c_str();
        const size_t n = estimates.size();
        printf("%-15s %5.0f %5.1f %-6s", model, fov, noise, m);
        printf(" %2d/%-3zu", fails, n);
        printf(" %9.4f %9.4f", quantile(rot, 0.5), quantile(rot, 0.9));
        printf(" %9.3f %9.3f", quantile(trans, 0.5), quantile(trans, 0.9));
        printf(" %8.1f\n", quantile(times, 0.5));
      }
    }
  }
  fclose(csv);
  printf("\nresults: %s\n", csv_path.c_str());
  return 0;
}
