/**
 * Camera calibration experiment
 *
 * Simulates calibration datasets of an AprilGrid, a checkerboard and a ChArUco
 * board for cameras with different fields of view (90 - 180 deg) and amounts of
 * distortion (including fisheye lenses), detects the corners, and puts them
 * through `CalibCamera` to see whether the ground truth camera parameters are
 * recovered.
 *
 * Settings are read from a YAML file, see config.yaml.
 *
 * Usage: exp_calib_camera <config.yaml>
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "calib/aprilgrid/AprilGridDetector.hpp"
#include "calib/CalibCamera.hpp"
#include "calib/charuco/CharucoDetector.hpp"
#include "calib/checkerboard/CheckerboardDetector.hpp"
#include "camera/Mei4.hpp"
#include "camera/Pinhole.hpp"
#include "core/DataType.hpp"
#include "core/Geometry.hpp"
#include "core/LinearAlgebra.hpp"
#include "core/Macros.hpp"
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

struct Case {
  std::string name;
  std::string model;
  int fov;
  std::string level;
  SimCamera params;
  double xi = 0.0;          // Mei4
  Vec4 dist = Vec4::Zero(); // BrownConrady4, Mei4: k1, k2, p1, p2
                            // KannalaBrandt4: k1..k4
  Vec2 dist_range;
  std::string skip_reason; // Empty if the camera can be simulated
};

/** Make the ground truth camera of a case */
static CameraGeometry make_gt_camera(const Case &c) {
  if (c.model == "KannalaBrandt4") {
    return c.params.make_kannala_brandt4(c.dist);
  } else if (c.model == "Mei4") {
    return c.params.make_mei4(c.xi, c.dist);
  }
  return c.params.make_brown_conrady4(c.dist);
}

/** Refine corners to sub-pixel accuracy, per target type */
struct RefineCorners {
  bool aprilgrid;
  bool checkerboard;
  bool charuco;
};

struct Settings {
  fs::path output_dir;
  bool save_samples;
  int num_views;
  unsigned int seed;
  RefineCorners refine_corners;
  std::vector<std::string> targets;
  std::vector<std::string> fit_models; // Camera models to calibrate with
  std::vector<std::string> inits;
  double max_tilt;
  double max_theta;      // Corner limit off the optical axis [deg]
  double max_theta_wide; // Same, of the models that support rays beyond 90 deg
  SimRenderer::RenderParams render;
  std::vector<Case> cases;

  /**
   * Corner limit off the optical axis [deg] when calibrating data of `c` with
   * `fit_model`. BrownConrady4 cannot represent rays 90 deg or more off the
   * optical axis, the other models can, which only matters for lenses with a
   * field of view above 180 deg.
   */
  /** Largest angle of the corners off the optical axis for `fit_model` */
  double limit(const Case &c, const std::string &fit_model) const {
    // The pinhole models project through z = 1, they cannot see 90 degrees
    const bool pinhole = (fit_model == "Pinhole");
    const bool brown = (fit_model.rfind("BrownConrady", 0) == 0);
    const bool wide = (pinhole == false && brown == false && c.fov > 180);
    return wide ? max_theta_wide : max_theta;
  }

  /** Load the settings of the config file `config_file` */
  Status load(const std::string &config_file) {
    ASSIGN_OR_RETURN(const YamlConfig config, YamlConfig::load(config_file));
    RETURN_IF_ERROR(parse(config, "output_dir", output_dir));
    RETURN_IF_ERROR(parse(config, "save_samples", save_samples));
    RETURN_IF_ERROR(parse(config, "num_views", num_views));
    RETURN_IF_ERROR(parse(config, "seed", seed));
    auto &refine = refine_corners;
    const std::string rc = "refine_corners.";
    RETURN_IF_ERROR(parse(config, rc + "aprilgrid", refine.aprilgrid));
    RETURN_IF_ERROR(parse(config, rc + "checkerboard", refine.checkerboard));
    RETURN_IF_ERROR(parse(config, rc + "charuco", refine.charuco));
    RETURN_IF_ERROR(parse(config, "targets", targets, false));
    RETURN_IF_ERROR(parse(config, "fit_models", fit_models, false));
    RETURN_IF_ERROR(parse(config, "initial_guesses", inits, false));
    RETURN_IF_ERROR(parse(config, "poses.max_tilt", max_tilt));
    RETURN_IF_ERROR(parse(config, "poses.max_theta", max_theta));
    RETURN_IF_ERROR(parse(config, "poses.max_theta_wide", max_theta_wide));
    RETURN_IF_ERROR(parse(config, "render.supersample", render.supersample));
    RETURN_IF_ERROR(parse(config, "render.margin", render.margin));
    RETURN_IF_ERROR(parse(config, "render.blur_sigma", render.blur_sigma));
    RETURN_IF_ERROR(parse(config, "render.noise_sigma", render.noise_sigma));

    // Ground truth cameras
    Vec2i resolution;
    double cx_offset, cy_offset, fy_ratio, mei_xi;
    std::vector<int> fovs;
    {
      std::vector<int> res;
      RETURN_IF_ERROR(parse(config, "camera.resolution", res, false));
      resolution = Vec2i{res.at(0), res.at(1)};
    }
    RETURN_IF_ERROR(parse(config, "camera.cx_offset", cx_offset));
    RETURN_IF_ERROR(parse(config, "camera.cy_offset", cy_offset));
    RETURN_IF_ERROR(parse(config, "camera.fy_ratio", fy_ratio));
    RETURN_IF_ERROR(parse(config, "camera.mei_xi", mei_xi));
    RETURN_IF_ERROR(parse(config, "fovs", fovs, false));

    for (const auto &model_node : config.root["models"]) {
      const std::string model = model_node.first.as<std::string>();
      for (const auto &level_node : model_node.second) {
        const std::string level = level_node.first.as<std::string>();
        const auto level_cfg = level_node.second;

        for (const int fov : fovs) {
          Case c;
          c.model = model;
          c.fov = fov;
          c.level = level;
          c.name = model + "_" + std::to_string(fov) + "_" + level;

          // Camera
          c.params.resolution = resolution;
          c.params.fov = fov;
          c.params.cx_offset = cx_offset;
          c.params.cy_offset = cy_offset;
          c.params.fy_ratio = fy_ratio;
          c.xi = mei_xi;
          if (model == "KannalaBrandt4") {
            const auto k = level_cfg["k"].as<std::vector<double>>();
            c.dist = Vec4{k[0], k[1], k[2], k[3]};
          } else {
            // Radius of the normalized image plane at the horizontal edge
            double r = 0.0;
            if (model == "Mei4") {
              r = mei_edge_radius(fov, mei_xi);
            } else {
              r = pinhole_edge_radius(fov);
            }
            const auto &cfg = level_cfg;
            const auto tan_d = cfg["tangential"].as<std::vector<double>>();
            const double r2 = r * r;
            const double k1 = cfg["radial_edge"].as<double>() / r2;
            const double k2 = cfg["radial2_edge"].as<double>() / (r2 * r2);
            c.dist = Vec4{k1, k2, tan_d[0], tan_d[1]};
          }

          // Distance range
          const auto dist_ranges = config.root["poses"]["dist_range"];
          const auto node = dist_ranges[std::to_string(fov)];
          const auto range = node.as<std::vector<double>>();
          c.dist_range = Vec2{range[0], range[1]};

          // Check the camera can be simulated
          if (model == "BrownConrady4" && fov >= 180) {
            c.skip_reason = "a pinhole camera cannot see 180 deg";
          } else {
            if (camera_is_monotonic(make_gt_camera(c)) == false) {
              c.skip_reason = "distortion folds the image over";
            }
          }
          cases.push_back(c);
        }
      }
    }

    return {};
  }
};

/******************************************************************************
 * CALIBRATION TARGETS
 *****************************************************************************/

/**
 * A calibration target of the experiment: the simulated target (renders the
 * texture, ground truth corners) and what `CalibCamera` needs to use it (the
 * library detector and the target config).
 */
struct CalibSimTarget {
  std::string name;
  SimTarget sim;

  /** Detect the target in an image */
  std::function<CalibTarget::Ptr(const cv::Mat &, const timestamp_t)> detect;

  /** Add the target to the calibration problem */
  std::function<void(CalibProblem &)> add_to;

  /** Remove a corner measurement, by point id */
  std::function<void(CalibTarget &, const int)> remove_corner;
};

static CalibSimTarget make_calib_sim_target(const std::string &name,
                                            const RefineCorners &refine) {
  CalibSimTarget t;
  t.name = name;

  if (name == "aprilgrid_kaess" || name == "aprilgrid_olsen") {
    const std::string detector_type = name.substr(strlen("aprilgrid_"));
    auto config = SimTarget::aprilgrid_config();
    config.refine_corners = refine.aprilgrid;
    auto detector = std::make_shared<AprilGridDetector>(config);
    detector->set_detector(detector_type);
    t.sim = SimTarget::aprilgrid(false, detector_type, refine.aprilgrid);
    t.detect = [detector](const cv::Mat &image,
                          const timestamp_t ts) -> CalibTarget::Ptr {
      return detector->detect(ts, 0, image)[0];
    };
    t.add_to = [config](CalibProblem &calib) {
      calib.add_target(config, tf_vec());
    };
    t.remove_corner = [](CalibTarget &grid, const int point_id) {
      grid.remove(point_id);
    };

  } else if (name == "checkerboard") {
    auto config = SimTarget::checkerboard_config();
    config.refine_corners = refine.checkerboard;
    auto detector = std::make_shared<CheckerboardDetector>(config);
    t.sim = SimTarget::checkerboard(refine.checkerboard);
    t.detect = [detector](const cv::Mat &image,
                          const timestamp_t ts) -> CalibTarget::Ptr {
      return detector->detect(ts, 0, image)[0];
    };
    t.add_to = [config](CalibProblem &calib) {
      calib.add_target(config, tf_vec());
    };
    t.remove_corner = [](CalibTarget &board, const int point_id) {
      board.remove(point_id);
    };

  } else if (name == "charuco") {
    auto config = SimTarget::charuco_config();
    config.refine_corners = refine.charuco;
    auto detector = std::make_shared<CharucoDetector>(config);
    t.sim = SimTarget::charuco(refine.charuco);
    t.detect = [detector](const cv::Mat &image,
                          const timestamp_t ts) -> CalibTarget::Ptr {
      return detector->detect(ts, 0, image)[0];
    };
    t.add_to = [config](CalibProblem &calib) {
      calib.add_target(config, tf_vec());
    };
    t.remove_corner = [](CalibTarget &board, const int point_id) {
      board.remove(point_id);
    };

  } else {
    FATAL("Unknown target [%s], must be one of [aprilgrid_kaess, "
          "aprilgrid_olsen, checkerboard, charuco]!",
          name.c_str());
  }

  return t;
}

/******************************************************************************
 * CALIBRATION
 *****************************************************************************/

struct CaseResult {
  Case c;
  std::string target;
  std::string fit_model; // Camera model of the calibration
  std::string init;      // Initial intrinsic guess: "default" or "near_truth"
  bool ok = false;
  std::string note;
  int num_views = 0;       // Views where the target was detected
  int num_views_used = 0;  // Views used by the calibrator
  int num_corners = 0;     // Corners used by the calibrator
  int num_outliers = 0;    // Corners with an error > 5 px
  VecX gt = zeros(8, 1);   // Ground truth intrinsic
  VecX est = zeros(8, 1);  // Estimated intrinsic
  double model_rmse = NAN; // Projection difference to ground truth [px]
  double model_max = NAN;
  double reproj_rmse = NAN; // Calibrator reprojection error [px]
  double solve_s = NAN;
};

static cv::Mat draw_overlay(const cv::Mat &image,
                            const std::vector<Vec2> &good,
                            const std::vector<Vec2> &bad) {
  cv::Mat bgr;
  cv::cvtColor(image, bgr, cv::COLOR_GRAY2BGR);
  for (const auto &z : good) {
    cv::circle(bgr, cv::Point2f(z.x(), z.y()), 3, cv::Scalar{0, 200, 0}, 1);
  }
  for (const auto &z : bad) {
    cv::circle(bgr, cv::Point2f(z.x(), z.y()), 4, cv::Scalar{0, 0, 255}, 1);
  }
  return bgr;
}

/** Calibrate from the detected targets with an initial intrinsic guess */
static CaseResult calibrate(CaseResult r,
                            const std::string &init,
                            const std::string &fit_model,
                            const CalibSimTarget &target,
                            const std::vector<CalibTarget::Ptr> &views,
                            const CameraGeometry &gt_camera,
                            const double max_theta) {
  r.init = init;
  r.fit_model = fit_model;
  if (r.num_views < 5) {
    r.note = "fewer than 5 views with a detected target";
    return r;
  }

  CalibCamera calib;
  calib.verbose = false;

  // Initial guess: the default (a 90 deg camera, no distortion), or the
  // ground truth with the focal lengths and principal point perturbed and
  // no distortion
  VecX initial;
  if (init == "near_truth") {
    initial = gt_camera.intrinsic;
    initial(0) *= 1.10;
    initial(1) *= 0.92;
    initial(2) += 8.0;
    initial(3) -= 6.0;
    initial.tail(4).setZero();
  }
  const auto &res = gt_camera.resolution;
  const Status added = calib.add_camera(0, fit_model, res, initial, tf_vec());
  if (added.ok() == false) {
    r.note = added.error;
    return r;
  }
  target.add_to(calib);
  for (const auto &view : views) {
    calib.add_camera_measurement(view->ts, 0, view);
  }

  const auto t_start = std::chrono::steady_clock::now();
  const Status solved = calib.solve();
  const auto t_end = std::chrono::steady_clock::now();
  r.solve_s = std::chrono::duration<double>(t_end - t_start).count();
  if (solved.ok() == false) {
    r.note = solved.error;
    return r;
  }

  r.est = calib.get_camera_geometry(0)->intrinsic;
  r.num_views_used = calib.poses.size();

  double sse = 0.0;
  int n = 0;
  for (const auto &[ts, cams] : calib.resblocks) {
    for (const auto &[cam_id, blocks] : cams) {
      for (const auto &block : blocks) {
        double error = 0.0;
        if (block->get_reproj_error(&error)) {
          sse += error * error;
          n++;
        }
      }
    }
  }
  r.num_corners = n;
  r.reproj_rmse = (n > 0) ? sqrt(sse / n) : NAN;

  // Compare against the ground truth
  if (r.est.allFinite() == false) {
    r.note = "non-finite parameters";
    return r;
  }
  const CameraGeometry est_camera{0, fit_model, gt_camera.resolution, r.est};
  model_error(gt_camera, est_camera, max_theta, r.model_rmse, r.model_max);
  r.ok = std::isfinite(r.model_rmse);

  return r;
}

/**
 * Render and detect the calibration targets from the same poses, and calibrate
 * from the same amount of data for every target: the views where every target
 * is detected with enough corners, and in each view the same number of corners
 * of every target (a random subset).
 */
static std::vector<CaseResult>
run_case(const Settings &s,
         const Case &c,
         const std::vector<CalibSimTarget> &targets,
         const std::vector<SimPoseSampling::CameraPose> &poses,
         const CameraGeometry &gt_camera,
         const SimRenderer &renderer,
         std::ofstream &corners_csv) {
  // Fit models by corner limit, widest first. Corners beyond a limit are
  // removed from the detections after the models of the wider limits have been
  // calibrated.
  std::map<double, std::vector<std::string>, std::greater<double>> groups;
  for (const auto &fit_model : s.fit_models) {
    groups[s.limit(c, fit_model)].push_back(fit_model);
  }
  const double widest = groups.begin()->first;
  const size_t num_targets = targets.size();
  const size_t num_poses = poses.size();

  // Render and detect
  struct Corner {
    int id;
    double theta; // Angle off the optical axis [deg]
    double error; // Distance to the ground truth projection [px]
    Vec2 keypoint;
  };
  // [target][view]
  std::vector<std::vector<CalibTarget::Ptr>> detections(num_targets);
  std::vector<std::vector<std::vector<Corner>>> corners(num_targets);
  std::vector<std::vector<cv::Mat>> images(num_targets);
  for (size_t t = 0; t < num_targets; ++t) {
    const auto &target = targets[t];
    const auto texture = target.sim.render(s.render.margin, s.render.ppm);
    std::mt19937 noise_gen{s.seed + 1};
    for (size_t i = 0; i < num_poses; ++i) {
      const auto image = renderer.render(texture, poses[i].T_TC, noise_gen);
      const auto detection = target.detect(image, (i + 1) * 100000000);

      // Ground truth projections, in order to drop corners that the camera
      // model cannot represent (too far off the optical axis) and to count
      // outliers
      std::vector<int> point_ids;
      Vec2s keypoints;
      Vec3s object_points;
      detection->get_measurements(point_ids, keypoints, object_points);

      const Mat4 T_CT = poses[i].T_TC.inverse();
      std::vector<Corner> view_corners;
      for (size_t j = 0; j < point_ids.size(); ++j) {
        const Vec3 p_C = tf_point(T_CT, target.sim.corners.at(point_ids[j]));
        const double theta = rad2deg(acos(p_C.z() / p_C.norm()));
        if (theta > widest) {
          target.remove_corner(*detection, point_ids[j]);
          continue;
        }
        Vec2 z_gt;
        gt_camera.project(p_C, z_gt);
        const double error = (keypoints[j] - z_gt).norm();
        const Corner corner{point_ids[j], theta, error, keypoints[j]};
        view_corners.push_back(corner);
      }
      detections[t].push_back(detection);
      corners[t].push_back(view_corners);
      if (s.save_samples && i < 6) {
        images[t].push_back(image);
      }
    }
  }

  // Calibrate with every camera model. The near truth initial guess is the
  // ground truth camera, which only a calibration with the same model has.
  std::vector<CaseResult> results;
  bool first_group = true;
  for (const auto &[limit, fit_models] : groups) {
    // Corners within the limit that are left, per target and view. A view is
    // used if every target has at least `min_corners` of them, and then every
    // target keeps the same number of corners, which is the smallest.
    const size_t min_corners = 10;
    std::vector<bool> used(num_poses, false);
    for (size_t i = 0; i < num_poses; ++i) {
      size_t keep = SIZE_MAX;
      std::vector<std::vector<size_t>> candidates(num_targets);
      for (size_t t = 0; t < num_targets; ++t) {
        for (size_t j = 0; j < corners[t][i].size(); ++j) {
          if (corners[t][i][j].theta <= limit) {
            candidates[t].push_back(j);
          }
        }
        keep = std::min(keep, candidates[t].size());
      }
      used[i] = (keep >= min_corners);

      for (size_t t = 0; t < num_targets; ++t) {
        // Keep a random subset of `keep` corners, drop the others
        std::mt19937 gen{s.seed + 1000003u * (i + 1) + t};
        std::shuffle(candidates[t].begin(), candidates[t].end(), gen);
        std::vector<bool> keep_corner(corners[t][i].size(), false);
        for (size_t k = 0; k < keep && used[i]; ++k) {
          keep_corner[candidates[t][k]] = true;
        }

        std::vector<Corner> kept;
        for (size_t j = 0; j < corners[t][i].size(); ++j) {
          if (keep_corner[j] || used[i] == false) {
            kept.push_back(corners[t][i][j]);
          } else {
            targets[t].remove_corner(*detections[t][i], corners[t][i][j].id);
          }
        }
        corners[t][i] = kept;
      }
    }

    // Save the corners and sample overlays of the first group
    if (first_group) {
      for (size_t t = 0; t < num_targets; ++t) {
        for (size_t i = 0; i < num_poses; ++i) {
          if (used[i] == false) {
            continue;
          }
          for (const auto &corner : corners[t][i]) {
            const Vec2 &z = corner.keypoint;
            corners_csv << c.name << "," << targets[t].name << ",";
            corners_csv << z.x() << "," << z.y() << "\n";
          }
        }
        for (size_t i = 0; i < images[t].size(); ++i) {
          std::vector<Vec2> good;
          std::vector<Vec2> bad;
          for (const auto &corner : corners[t][i]) {
            (corner.error > 5.0 ? bad : good).push_back(corner.keypoint);
          }
          char name[64];
          snprintf(name, sizeof(name), "view_%02zu.png", i);
          const std::string view = c.name + "_" + targets[t].name;
          const auto dir = s.output_dir / "samples" / "views" / view;
          fs::create_directories(dir);
          cv::imwrite(dir / name, draw_overlay(images[t][i], good, bad));
        }
      }
      first_group = false;
    }

    for (size_t t = 0; t < num_targets; ++t) {
      CaseResult r;
      r.c = c;
      r.target = targets[t].name;
      r.gt = gt_camera.intrinsic;
      std::vector<CalibTarget::Ptr> views;
      for (size_t i = 0; i < num_poses; ++i) {
        if (used[i] == false) {
          continue;
        }
        views.push_back(detections[t][i]);
        for (const auto &corner : corners[t][i]) {
          r.num_outliers += (corner.error > 5.0) ? 1 : 0;
        }
      }
      r.num_views = views.size();

      for (const auto &fit_model : fit_models) {
        for (const auto &init : s.inits) {
          if (init == "near_truth" && fit_model != c.model) {
            continue;
          }
          results.push_back(calibrate(r,
                                      init,
                                      fit_model,
                                      targets[t],
                                      views,
                                      gt_camera,
                                      limit));
        }
      }
    }
  }
  return results;
}

/******************************************************************************
 * OUTPUT
 *****************************************************************************/

static void save_results(const fs::path &path,
                         const std::vector<CaseResult> &results) {
  std::ofstream f{path};
  f << "case,model,fov,level,target,fit_model,init,ok,note,views,views_used,"
       "corners,outlier_corners";
  const char *names[4] = {"fx", "fy", "cx", "cy"};
  for (const auto *suffix : {"_gt", "_est"}) {
    for (const auto *name : names) {
      f << "," << name << suffix;
    }
  }
  f << ",model_rmse_px,model_max_px,reproj_rmse_px,solve_s,est_params\n";

  for (const auto &r : results) {
    f << r.c.name << "," << r.c.model << "," << r.c.fov << "," << r.c.level;
    f << "," << r.target << "," << r.fit_model << "," << r.init;
    f << "," << r.ok << ",\"" << r.note << "\"";
    f << "," << r.num_views << "," << r.num_views_used;
    f << "," << r.num_corners << "," << r.num_outliers;
    for (const auto &v : {r.gt, r.est}) {
      for (int i = 0; i < 4; ++i) {
        f << "," << v(i);
      }
    }
    f << "," << r.model_rmse << "," << r.model_max << "," << r.reproj_rmse;
    f << "," << r.solve_s << ",\"";
    for (int i = 0; i < r.est.size(); ++i) {
      f << (i ? " " : "") << r.est(i);
    }
    f << "\"\n";
  }
}

static void save_target_samples(const Settings &s) {
  const auto dir = s.output_dir / "samples" / "targets";
  fs::create_directories(dir);

  std::vector<SimTarget> targets;
  targets.push_back(SimTarget::aprilgrid(true, "kaess"));
  targets.push_back(SimTarget::aprilgrid(false, "kaess"));
  targets.push_back(SimTarget::checkerboard());
  targets.push_back(SimTarget::charuco());
  for (const auto &target : targets) {
    const cv::Mat image = target.render(s.render.margin, s.render.ppm);
    cv::imwrite(dir / (target.name + ".png"), image);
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
  Settings s;
  const Status status = s.load(argv[1]);
  if (status.ok() == false) {
    LOG_ERROR("%s", status.error.c_str());
    return -1;
  }
  fs::create_directories(s.output_dir);
  if (s.save_samples) {
    save_target_samples(s);
  }

  std::ofstream corners_csv{s.output_dir / "corners.csv"};
  corners_csv << "case,target,u,v\n";

  std::vector<CalibSimTarget> targets;
  for (const auto &name : s.targets) {
    targets.push_back(make_calib_sim_target(name, s.refine_corners));
  }

  std::vector<CaseResult> results;
  for (const auto &c : s.cases) {
    if (c.skip_reason.empty() == false) {
      printf("%-26s skipped: %s\n", c.name.c_str(), c.skip_reason.c_str());
      for (const auto &target : targets) {
        for (const auto &fit_model : s.fit_models) {
          for (const auto &init : s.inits) {
            if (init == "near_truth" && fit_model != c.model) {
              continue;
            }
            CaseResult r;
            r.c = c;
            r.target = target.name;
            r.fit_model = fit_model;
            r.init = init;
            r.note = "skipped: " + c.skip_reason;
            results.push_back(r);
          }
        }
      }
      continue;
    }

    // Camera and renderer (shared by the targets)
    const auto gt_camera = make_gt_camera(c);
    const SimRenderer renderer{s.render, gt_camera};
    const double pose_theta = s.limit(c, c.model);
    SimPoseSampling sampling;
    sampling.seed = s.seed;
    sampling.num_poses = s.num_views;
    sampling.min_dist = c.dist_range.x();
    sampling.max_dist = c.dist_range.y();
    sampling.max_tilt = s.max_tilt;

    // Sample render, looking straight at an AprilGrid
    if (s.save_samples) {
      const auto dir = s.output_dir / "samples" / "cameras";
      fs::create_directories(dir);
      const auto board = SimTarget::aprilgrid(false, "kaess");
      const Vec3 center{board.width / 2.0, board.height / 2.0, 0.0};
      Mat4 T_TC = tf(rotx(M_PI), center + Vec3{0.0, 0.0, c.dist_range.x()});
      std::mt19937 gen{0};
      const cv::Mat texture = board.render(s.render.margin, s.render.ppm);
      const cv::Mat image = renderer.render(texture, T_TC, gen);
      cv::imwrite(dir / (c.name + ".png"), image);
    }

    // Poses where the whole board of every target is visible, so that all the
    // targets are calibrated from the same views
    double width = 0.0;
    double height = 0.0;
    std::map<int, Vec3> points;
    for (const auto &target : targets) {
      width = std::max(width, target.sim.width);
      height = std::max(height, target.sim.height);
      for (const auto &[id, p_T] : target.sim.corners) {
        points[static_cast<int>(points.size())] = p_T;
      }
    }
    const auto &gt = gt_camera;
    const double theta = pose_theta;
    const double w = width;
    const double h = height;
    const auto &pts = points;
    const auto poses = sampling.sample_poses_full_board(w, h, pts, gt, theta);
    if (static_cast<int>(poses.size()) < s.num_views) {
      const char *name = c.name.c_str();
      const char *fmt = "%-26s only %zu of %d poses see the whole boards\n";
      printf(fmt, name, poses.size(), s.num_views);
    }

    auto &csv = corners_csv;
    const auto case_res = run_case(s, c, targets, poses, gt, renderer, csv);
    for (const auto &r : case_res) {

      printf("%-26s %-15s fit %-6.6s %-10s views %3d/%3d corners %6d "
             "outliers %4d  ",
             c.name.c_str(),
             r.target.c_str(),
             r.fit_model.c_str(),
             r.init.c_str(),
             r.num_views_used,
             r.num_views,
             r.num_corners,
             r.num_outliers);
      if (r.ok) {
        printf("model rmse %9.3f px  ", r.model_rmse);
        printf("max %10.3f px  reproj %.3f px\n", r.model_max, r.reproj_rmse);

      } else {
        printf("FAILED: %s\n", r.note.c_str());
      }
      fflush(stdout);
      results.push_back(r);
    }
  }
  save_results(s.output_dir / "results.csv", results);
  printf("\nResults saved to [%s]\n", s.output_dir.c_str());

  return 0;
}
