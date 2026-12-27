/**
 * Detector experiment
 *
 * Simulates a camera at different poses in-front of a calibration target and
 * compares how well the following targets are detected:
 *
 * - AprilGrid, kalibr style (black squares between tags)
 * - AprilGrid, without black squares
 * - Checkerboard
 * - ChArUco
 *
 * Every target is viewed from the same set of camera poses. Images are
 * rendered by ray casting each pixel onto the target plane, so the ground
 * truth corner locations are known exactly.
 *
 * Settings are read from a YAML file, see config.yaml.
 *
 * Usage: exp_calib_target_detector <config.yaml>
 */
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <random>
#include <utility>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "camera/CameraGeometry.hpp"
#include "core/DataType.hpp"
#include "core/Statistics.hpp"
#include "core/Transform.hpp"
#include "core/YamlConfig.hpp"
#include "sim/SimCamera.hpp"
#include "sim/SimPoseSampling.hpp"
#include "sim/SimRenderer.hpp"
#include "sim/SimTarget.hpp"

using namespace cartesian;

/******************************************************************************
 * SETTINGS
 *****************************************************************************/

struct Settings {
  // General
  fs::path output_dir;
  bool save_images;
  int num_poses;
  unsigned int seed;
  struct {
    bool aprilgrid;
    bool checkerboard;
    bool charuco;
  } refine_corners; // Refine corners to sub-pixel accuracy, per target type
  std::vector<std::string> apriltag_detectors;

  // Camera
  double fov;   // Horizontal field of view [deg]
  bool distort; // Add lens distortion

  // Camera pose sampling
  double min_dist; // Distance to board center [m]
  double max_dist;
  double max_tilt; // Angle between optical axis and target normal [deg]

  // Image rendering
  int supersample;    // Anti-aliasing
  double margin;      // White margin around board [m]
  double blur_sigma;  // Gaussian blur [px]
  double noise_sigma; // Gaussian noise [intensity]

  // Evaluation
  double outlier_px; // Corner error larger than this is an outlier

  /** Load the settings of the config file `config_file` */
  Status load(const std::string &config_file) {
    ASSIGN_OR_RETURN(const YamlConfig config, YamlConfig::load(config_file));
    RETURN_IF_ERROR(parse(config, "output_dir", output_dir));
    RETURN_IF_ERROR(parse(config, "save_images", save_images));
    RETURN_IF_ERROR(parse(config, "num_poses", num_poses));
    RETURN_IF_ERROR(parse(config, "seed", seed));
    auto &refine = refine_corners;
    const std::string rc = "refine_corners.";
    RETURN_IF_ERROR(parse(config, rc + "aprilgrid", refine.aprilgrid));
    RETURN_IF_ERROR(parse(config, rc + "checkerboard", refine.checkerboard));
    RETURN_IF_ERROR(parse(config, rc + "charuco", refine.charuco));
    RETURN_IF_ERROR(parse(config, "apriltag_detectors", apriltag_detectors));
    RETURN_IF_ERROR(parse(config, "camera.fov", fov));
    RETURN_IF_ERROR(parse(config, "camera.distort", distort));
    RETURN_IF_ERROR(parse(config, "poses.min_dist", min_dist));
    RETURN_IF_ERROR(parse(config, "poses.max_dist", max_dist));
    RETURN_IF_ERROR(parse(config, "poses.max_tilt", max_tilt));
    RETURN_IF_ERROR(parse(config, "render.supersample", supersample));
    RETURN_IF_ERROR(parse(config, "render.margin", margin));
    RETURN_IF_ERROR(parse(config, "render.blur_sigma", blur_sigma));
    RETURN_IF_ERROR(parse(config, "render.noise_sigma", noise_sigma));
    RETURN_IF_ERROR(parse(config, "evaluation.outlier_px", outlier_px));

    return {};
  }
};

/******************************************************************************
 * METRICS
 *****************************************************************************/

struct Result {
  int pose_index = 0;
  std::string target;
  double dist = 0.0;
  double tilt = 0.0;
  double roll = 0.0;
  int num_visible = 0;    // Ground truth corners inside the image
  int num_detected = 0;   // Detected corners that are visible
  int num_outliers = 0;   // Detected corners with error > outlier_px
  int num_inliers = 0;    // Detected corners with error <= outlier_px
  double sse = 0.0;       // Inlier squared error sum [px^2]
  Vec2 sum_err{0.0, 0.0}; // Inlier signed error sum [px]
  double detect_ms = 0.0; // Detection time [ms]
  std::vector<std::pair<int, Vec2>> errors; // Inlier corner errors (id, error)

  double rmse() const {
    return (num_inliers > 0) ? sqrt(sse / num_inliers) : NAN;
  }
};

static Result evaluate(const double outlier_px,
                       const CameraGeometry &camera,
                       const SimTarget &target,
                       const SimPoseSampling::CameraPose &pose,
                       const int pose_index,
                       const cv::Mat &image) {
  Result r;
  r.pose_index = pose_index;
  r.target = target.name;
  r.dist = pose.dist;
  r.tilt = pose.tilt;
  r.roll = pose.roll;

  // Ground truth corner projections
  const Mat4 T_CT = pose.T_TC.inverse();
  std::map<int, Vec2> gt;
  for (const auto &[id, p_T] : target.corners) {
    Vec2 z;
    const Vec3 p_C = tf_point(T_CT, p_T);
    if (camera.project(p_C, z) != 0) {
      continue;
    }
    // Keep a border so that corners are fully visible to the detector
    const double b = 5.0;
    const bool x_out = z.x() < b || z.x() > image.cols - b;
    const bool y_out = z.y() < b || z.y() > image.rows - b;
    if (x_out || y_out) {
      continue;
    }
    gt[id] = z;
  }
  r.num_visible = gt.size();

  // Compare detections
  const auto t_start = std::chrono::steady_clock::now();
  const auto detected = target.detect(image);
  const auto t_end = std::chrono::steady_clock::now();
  using Millis = std::chrono::duration<double, std::milli>;
  r.detect_ms = Millis(t_end - t_start).count();

  for (const auto &[id, z] : detected) {
    if (gt.count(id) == 0) {
      continue; // Not expected to be visible
    }

    r.num_detected++;
    const Vec2 err = z - gt.at(id);
    if (err.norm() > outlier_px) {
      r.num_outliers++;
    } else {
      r.sse += err.squaredNorm();
      r.sum_err += err;
      r.num_inliers++;
      r.errors.emplace_back(id, err);
    }
  }

  return r;
}

/******************************************************************************
 * OUTPUT
 *****************************************************************************/

static void save_csv(const fs::path &path, const std::vector<Result> &results) {
  std::ofstream f{path};
  f << "pose,target,dist_m,tilt_deg,roll_deg,num_visible,num_detected,"
       "num_outliers,rmse_px,bias_x_px,bias_y_px,detect_ms\n";
  for (const auto &r : results) {
    const double bias_x = r.num_inliers ? r.sum_err.x() / r.num_inliers : NAN;
    const double bias_y = r.num_inliers ? r.sum_err.y() / r.num_inliers : NAN;
    f << r.pose_index << "," << r.target << ",";
    f << r.dist << "," << r.tilt << "," << r.roll << ",";
    f << r.num_visible << "," << r.num_detected << "," << r.num_outliers << ",";
    f << r.rmse() << "," << bias_x << "," << bias_y << ",";
    f << r.detect_ms << "\n";
  }
}

/** Save inlier corner errors, one row per detected corner */
static void save_errors_csv(const fs::path &path,
                            const std::vector<Result> &results) {
  std::ofstream f{path};
  f << "pose,target,corner_id,dist_m,tilt_deg,roll_deg,err_x_px,err_y_px\n";
  for (const auto &r : results) {
    for (const auto &[id, err] : r.errors) {
      f << r.pose_index << "," << r.target << "," << id << ",";
      f << r.dist << "," << r.tilt << "," << r.roll << ",";
      f << err.x() << "," << err.y() << "\n";
    }
  }
}

/** Print summary table, results grouped by `bin(result)` for each target */
template <typename F>
static void print_summary(const std::string &title,
                          const std::vector<std::string> &targets,
                          const std::vector<Result> &results,
                          const std::vector<std::string> &bin_names,
                          F bin) {
  printf("\n%s\n", title.c_str());
  printf("%-24s %-9s %6s ", "target", "bin", "poses");
  printf("%9s %9s %9s ", "detect[%]", "recall[%]", "outlier[%]");
  printf("%9s %9s %9s\n", "rmse[px]", "bias[px]", "time[ms]");
  printf("%s\n", std::string(94, '-').c_str());

  for (const auto &target : targets) {
    for (size_t b = 0; b < bin_names.size(); ++b) {
      int poses = 0;
      int detected_poses = 0;
      double recall_sum = 0.0;
      int detected = 0;
      int outliers = 0;
      int inliers = 0;
      double sse = 0.0;
      Vec2 sum_err{0.0, 0.0};
      double time_sum = 0.0;
      for (const auto &r : results) {
        const bool other_bin = bin(r) != static_cast<int>(b);
        if (r.target != target || other_bin || r.num_visible == 0) {
          continue;
        }
        poses++;
        detected_poses += (r.num_inliers > 0) ? 1 : 0;
        recall_sum += double(r.num_inliers) / r.num_visible;
        detected += r.num_detected;
        outliers += r.num_outliers;
        inliers += r.num_inliers;
        sse += r.sse;
        sum_err += r.sum_err;
        time_sum += r.detect_ms;
      }
      if (poses == 0) {
        continue;
      }

      const char *t = target.c_str();
      const char *name = bin_names[b].c_str();
      const double detect = 100.0 * detected_poses / poses;
      const double recall = 100.0 * recall_sum / poses;
      const double outlier = (detected > 0) ? 100.0 * outliers / detected : NAN;
      const double rmse = (inliers > 0) ? sqrt(sse / inliers) : NAN;
      const double bias = (inliers > 0) ? (sum_err / inliers).norm() : NAN;
      const double ms = time_sum / poses;
      printf("%-24s %-9s %6d ", t, name, poses);
      printf("%9.1f %9.1f %9.1f ", detect, recall, outlier);
      printf("%9.3f %9.3f %9.2f\n", rmse, bias, ms);
    }
  }
}

/******************************************************************************
 * MAIN
 *****************************************************************************/

int main(int argc, char *argv[]) {
  if (argc != 2) {
    printf("Usage: %s <config.yaml>\n", argv[0]);
    return -1;
  }
  Settings settings;
  const Status status = settings.load(argv[1]);
  if (status.ok() == false) {
    LOG_ERROR("%s", status.error.c_str());
    return -1;
  }
  fs::create_directories(settings.output_dir);

  // Setup
  SimCamera sim_camera;
  sim_camera.fov = settings.fov;
  Vec4 dist = Vec4::Zero();
  if (settings.distort) {
    dist = Vec4{-0.28, 0.07, 1e-4, -1e-4};
  }
  const auto camera = sim_camera.make_brown_conrady4(dist);
  SimRenderer::RenderParams render_params;
  render_params.supersample = settings.supersample;
  render_params.margin = settings.margin;
  render_params.blur_sigma = settings.blur_sigma;
  render_params.noise_sigma = settings.noise_sigma;
  SimRenderer renderer{render_params, camera};
  std::vector<SimTarget> targets;
  for (const auto &detector_type : settings.apriltag_detectors) {
    const bool refine = settings.refine_corners.aprilgrid;
    targets.push_back(SimTarget::aprilgrid(true, detector_type, refine));
    targets.push_back(SimTarget::aprilgrid(false, detector_type, refine));
  }
  const auto &refine = settings.refine_corners;
  targets.push_back(SimTarget::checkerboard(refine.checkerboard));
  targets.push_back(SimTarget::charuco(refine.charuco));

  // Camera poses (shared by all targets)
  SimPoseSampling sampling;
  sampling.seed = settings.seed;
  sampling.num_poses = settings.num_poses;
  sampling.min_dist = settings.min_dist;
  sampling.max_dist = settings.max_dist;
  sampling.max_tilt = settings.max_tilt;
  const auto &board = targets.front();
  const auto poses = sampling.sample_poses(board.width, board.height);

  // Sanity check - frontal view without blur and noise, the ground truth and
  // detections should agree to within a fraction of a pixel
  {
    SimRenderer::RenderParams clean = render_params;
    clean.blur_sigma = 0.0;
    clean.noise_sigma = 0.0;
    SimRenderer clean_renderer{clean, camera};
    std::mt19937 gen{0};

    printf("Sanity check (frontal view, 1m, no blur, no noise)\n");
    for (auto &target : targets) {
      const Vec3 center{target.width / 2.0, target.height / 2.0, 0.0};
      SimPoseSampling::CameraPose pose;
      pose.T_TC = tf(Mat3{Mat3::Identity()}, center + Vec3{0.0, 0.0, 1.0});
      pose.T_TC.block<3, 3>(0, 0) = rotx(M_PI); // Look down at the board
      pose.dist = 1.0;

      const auto texture = target.render(clean.margin, clean.ppm);
      const auto image = clean_renderer.render(texture, pose.T_TC, gen);
      const double px = settings.outlier_px;
      const auto r = evaluate(px, camera, target, pose, 0, image);
      printf("  %-24s ", r.target.c_str());
      printf("visible: %3d  detected: %3d  ", r.num_visible, r.num_detected);
      printf("outliers: %3d  rmse: %.3f px\n", r.num_outliers, r.rmse());
    }
    printf("\n");
  }

  // Simulate
  std::mt19937 noise_gen{settings.seed + 1};
  std::vector<Result> results;
  std::vector<std::string> target_names;
  for (auto &target : targets) {
    target_names.push_back(target.name);
    const auto texture = target.render(settings.margin, render_params.ppm);
    if (settings.save_images) {
      fs::create_directories(settings.output_dir / target.name);
      cv::imwrite(settings.output_dir / target.name / "texture.png", texture);
    }

    printf("Simulating [%s] ", target.name.c_str());
    fflush(stdout);
    for (size_t i = 0; i < poses.size(); ++i) {
      const auto image = renderer.render(texture, poses[i].T_TC, noise_gen);
      if (settings.save_images) {
        char name[32];
        snprintf(name, sizeof(name), "%04zu.png", i);
        cv::imwrite(settings.output_dir / target.name / name, image);
      }
      const double px = settings.outlier_px;
      const auto &pose = poses[i];
      results.push_back(evaluate(px, camera, target, pose, i, image));
      if (i % 20 == 0) {
        printf(".");
        fflush(stdout);
      }
    }
    printf("\n");
  }
  save_csv(settings.output_dir / "results.csv", results);
  save_errors_csv(settings.output_dir / "errors.csv", results);

  // Summaries
  const auto &names = target_names;
  auto all_bin = [](const Result &) { return 0; };
  print_summary("All poses", names, results, {"all"}, all_bin);

  std::vector<std::string> tilt_bins;
  tilt_bins = {"0-15", "15-30", "30-45", "45-60", "60-75"};
  auto tilt_bin = [](const Result &r) {
    return std::min(int(r.tilt / 15.0), 4);
  };
  std::string tilt_title = "By tilt (angle between optical axis";
  tilt_title += " and board normal) [deg]";
  print_summary(tilt_title, names, results, tilt_bins, tilt_bin);

  std::vector<std::string> dist_bins;
  dist_bins = {"0.8-1.0", "1.0-1.5", "1.5-2.0", "2.0-2.5"};
  auto dist_bin = [](const Result &r) {
    if (r.dist < 1.0) {
      return 0;
    } else if (r.dist < 1.5) {
      return 1;
    } else if (r.dist < 2.0) {
      return 2;
    }
    return 3;
  };
  print_summary("By distance [m]", names, results, dist_bins, dist_bin);

  printf("\nResults saved to [%s]\n", settings.output_dir.c_str());

  return 0;
}
