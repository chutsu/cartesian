#include "CalibCameraLidar.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <iterator>
#include <limits>

#include "../core/Geometry.hpp"
#include "../core/Statistics.hpp"
#include "../core/Transform.hpp"
#include "../core/YamlConfig.hpp"
#include "../lidar/LidarTarget.hpp"

#include "SolvePnp.hpp"

namespace cartesian {

////////////////////////////////////////////////////////////////////////////////
// VIEW METHODS                                                               //
////////////////////////////////////////////////////////////////////////////////

Status CalibCameraLidar::load(const std::string &config_path) {
  RETURN_IF_ERROR(CalibProblem::load(config_path));

  // The boards of the targets, [min_x, min_y, max_x, max_y]
  ASSIGN_OR_RETURN(const YamlConfig config, YamlConfig::load(config_path));
  for (const auto &[target_id, _] : target_geometries) {
    const std::string key = "board" + std::to_string(target_id);
    if (yaml_has_key(config, key) == 0) {
      continue;
    }
    Vec4 board;
    RETURN_IF_ERROR(parse(config, key, board));
    add_board(target_id, board.head<2>(), board.tail<2>());
  }

  return {};
}

void CalibCameraLidar::add_board(const int target_id,
                                 const Vec2 &min_xy,
                                 const Vec2 &max_xy) {
  boards[target_id] = {min_xy, max_xy};
}

std::map<timestamp_t, CalibCameraLidar::ViewSet>
CalibCameraLidar::get_viewsets() const {
  std::map<timestamp_t, ViewSet> viewsets;
  for (const auto &[camera_id, measurements] : camera_data) {
    for (const auto &[ts, targets] : measurements) {
      for (const auto &[target_id, target] : targets) {
        viewsets[ts][camera_id][target_id] = target;
      }
    }
  }
  return viewsets;
}

StatusOr<Mat4>
CalibCameraLidar::estimate_view_pose(const ViewSet &viewset) const {
  // The target the most detected
  int best_count = 0;
  CalibTarget::Ptr best;
  for (const auto &[camera_id, targets] : viewset) {
    for (const auto &[target_id, target] : targets) {
      if (target->get_num_detected() > best_count) {
        best_count = target->get_num_detected();
        best = target;
      }
    }
  }
  const int min_points = 10;
  if (best_count < min_points) {
    return STATUS_ERROR(NOT_FOUND, "Only %d target points!", best_count);
  }

  // Its pose T_CiTj with PnP, and the pose T_C0T0 of target 0
  const auto &camera = camera_geometries.at(best->camera_id);
  const auto &target = target_geometries.at(best->target_id);
  Mat4 T_CiTj;
  if (SolvePnp::estimate(camera, best, T_CiTj) != 0) {
    return STATUS_ERROR(NOT_CONVERGED, "PnP failed!");
  }
  const Mat4 T_C0Ci = tf(camera->extrinsic);
  const Mat4 T_TjT0 = tf_inv(tf(target->extrinsic));
  return T_C0Ci * T_CiTj * T_TjT0;
}

std::map<timestamp_t, CalibCameraLidar::Interval>
CalibCameraLidar::find_still_views(
    const std::map<timestamp_t, Mat4> &view_poses) const {
  // The pose of `ts` within the thresholds of the pose of `ts_start`
  auto still = [&](const timestamp_t ts_start, const timestamp_t ts) {
    const Mat4 dT = tf_inv(view_poses.at(ts_start)) * view_poses.at(ts);
    const double angle = Eigen::AngleAxisd(tf_rot(dT)).angle();
    const double dist = tf_trans(dT).norm();
    return angle < still_rotation && dist < still_translation;
  };

  // The longest runs of still poses, from the first pose of each run
  std::vector<timestamp_t> t;
  for (const auto &[ts, _] : view_poses) {
    t.push_back(ts);
  }
  const size_t n = t.size();
  const timestamp_t min_duration = still_duration * 1e9;
  std::map<timestamp_t, Interval> views;
  size_t i = 0;
  while (i < n) {
    size_t j = i;
    while (j + 1 < n && still(t[i], t[j + 1])) {
      j++;
    }
    if (t[j] - t[i] < min_duration) {
      i++;
      continue;
    }

    // The view is the pose in the middle of the interval
    views[t[(i + j) / 2]] = Interval{t[i], t[j]};
    i = j + 1;
  }

  return views;
}

void CalibCameraLidar::add_view(const timestamp_t ts,
                                const Mat4 &T_C0T0,
                                const ViewSet &viewset) {
  add_pose(ts, T_C0T0);
  double *pose = get_pose_ptr(ts);

  for (const auto &[camera_id, targets] : viewset) {
    const auto &camera = get_camera_geometry(camera_id);
    for (const auto &[target_id, target] : targets) {
      std::vector<int> point_ids;
      Vec2s keypoints;
      Vec3s object_points;
      target->get_measurements(point_ids, keypoints, object_points);
      if (keypoints.size() < 10) {
        continue;
      }

      const auto &geom = get_target_geometry(target_id);
      for (size_t i = 0; i < point_ids.size(); i++) {
        const int pid = point_ids[i];
        const Vec2 &z = keypoints[i];
        const Mat2 covar = camera_sigma * camera_sigma * Mat2::Identity();
        auto f = CalibCameraFactor::create(camera, geom, pid, pose, z, covar);
        block_ids[f.get()] = add_residual_block(f);
        camera_factors[ts].push_back(f);
      }
    }
  }
}

LidarScan::Ptr CalibCameraLidar::find_scan(const int lidar_id,
                                           const timestamp_t ts) const {
  if (lidar_data.count(lidar_id) == 0) {
    return nullptr;
  }

  // The scans just before and after `ts`
  const auto &scans = lidar_data.at(lidar_id);
  const auto after = scans.lower_bound(ts);
  LidarScan::Ptr best;
  timestamp_t best_dt = std::numeric_limits<timestamp_t>::max();
  auto check = [&](const auto &it) {
    const timestamp_t dt = std::abs(it->first - ts);
    if (dt < best_dt) {
      best_dt = dt;
      best = it->second;
    }
  };
  if (after != scans.end()) {
    check(after);
  }
  if (after != scans.begin()) {
    check(std::prev(after));
  }

  const timestamp_t max_dt = max_time_diff * 1e9;
  return (best_dt <= max_dt) ? best : nullptr;
}

LidarScan::Ptr CalibCameraLidar::merge_scans(const int lidar_id,
                                             const timestamp_t start,
                                             const timestamp_t end) const {
  if (lidar_data.count(lidar_id) == 0) {
    return nullptr;
  }

  // The scans that may have points in [start, end], a scan is shorter than 1s
  const auto &scans = lidar_data.at(lidar_id);
  const timestamp_t max_scan_time = 1000000000;
  auto merged = std::make_shared<LidarScan>();
  merged->ts = start;
  auto it = scans.lower_bound(start - max_scan_time);
  for (; it != scans.end() && it->first <= end; it++) {
    const auto &scan = it->second;
    const auto &I = scan->intensities;
    for (size_t k = 0; k < scan->points.size(); k++) {
      const timestamp_t ts = scan->timestamps[k];
      if (ts < start || ts > end) {
        continue;
      }
      const double intensity = I.empty() ? 0.0 : I[k];
      merged->add(ts, scan->points[k], intensity);
    }
  }

  return merged->points.empty() ? nullptr : merged;
}

LidarScan::Ptr CalibCameraLidar::get_view_scan(const int lidar_id,
                                               const timestamp_t ts) const {
  const auto &[start, end] = view_intervals.at(ts);
  if (start == end) {
    return find_scan(lidar_id, ts);
  }
  return merge_scans(lidar_id, start, end);
}

CalibCameraLidar::TargetPoints
CalibCameraLidar::find_target_points(const int lidar_id, const double margin) {
  const Mat4 T_LC0 = tf_inv(tf(get_lidar_geometry(lidar_id)->extrinsic));

  TargetPoints target_points;
  for (const auto &[ts, pose] : poses) {
    const auto scan = get_view_scan(lidar_id, ts);
    if (scan == nullptr) {
      continue;
    }

    for (const auto &[target_id, target] : target_geometries) {
      // The rectangle of the target points, in the target frame
      Vec2 min_xy = Vec2::Constant(std::numeric_limits<double>::max());
      Vec2 max_xy = -min_xy;
      for (const auto &[_, p] : target->points) {
        min_xy = min_xy.cwiseMin(p.head<2>());
        max_xy = max_xy.cwiseMax(p.head<2>());
      }

      // The target in the scan, around its pose from the camera
      const Mat4 T_C0Tj = tf(pose) * tf(target->extrinsic);
      const Mat4 T_LTj = T_LC0 * T_C0Tj;
      const auto &pts = scan->points;
      const auto &min = min_xy;
      const auto &max = max_xy;
      const double th = plane_threshold;
      const auto ids = lidar_target_points(pts, T_LTj, min, max, margin, th);
      if (ids.ok() == false) {
        continue; // The target is not in the scan
      }

      auto &points = target_points[ts][target_id];
      for (const int i : *ids) {
        points.push_back(pts[i]);
      }
    }
  }

  return target_points;
}

////////////////////////////////////////////////////////////////////////////////
// SOLVE                                                                      //
////////////////////////////////////////////////////////////////////////////////

Status CalibCameraLidar::add_views() {
  // The poses of the targets of every image
  const auto viewsets = get_viewsets();
  std::map<timestamp_t, Mat4> view_poses;
  for (const auto &[ts, viewset] : viewsets) {
    const auto T_C0T0 = estimate_view_pose(viewset);
    if (T_C0T0.ok()) {
      view_poses[ts] = *T_C0T0;
    }
  }

  // The views, the still intervals, or every image
  if (still_duration > 0.0) {
    view_intervals = find_still_views(view_poses);
  } else {
    for (const auto &[ts, _] : view_poses) {
      view_intervals[ts] = Interval{ts, ts};
    }
  }
  if (view_intervals.empty()) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No still views!");
  }

  for (const auto &[ts, _] : view_intervals) {
    add_view(ts, view_poses.at(ts), viewsets.at(ts));
  }
  return {};
}

bool CalibCameraLidar::use_view(const int lidar_id,
                                const timestamp_t ts,
                                const int target_id) const {
  if (lidar_views.count(lidar_id) == 0) {
    return true; // Without an initial guess, all the views
  }
  return lidar_views.at(lidar_id).count({ts, target_id}) > 0;
}

Status CalibCameraLidar::initialize_lidar_extrinsic(const int lidar_id) {
  // The planes of the targets from the cameras and from the LiDAR
  std::vector<Plane> planes_C0;
  std::vector<Plane> planes_L;
  std::vector<std::pair<timestamp_t, int>> views;
  const auto target_points = find_target_points(lidar_id, init_margin);
  for (const auto &[ts, targets] : target_points) {
    for (const auto &[target_id, points] : targets) {
      const auto &target = target_geometries.at(target_id);
      const Mat4 T_C0Tj = tf(poses.at(ts)) * tf(target->extrinsic);
      planes_C0.push_back(target_plane(T_C0Tj));
      planes_L.push_back(lidar_plane(points));
      views.emplace_back(ts, target_id);
    }
  }

  // The extrinsic of the views that agree, the views used
  const auto &p_C0 = planes_C0;
  const auto &p_L = planes_L;
  const double angle = init_angle;
  const double dist = init_dist;
  const auto &lidar = get_lidar_geometry(lidar_id);
  const Vec3 r = tf_trans(tf(lidar->extrinsic)); // The guess
  std::vector<int> ids;
  const auto T = lidar_init_extrinsic(p_C0, p_L, r, angle, dist, 200, &ids);
  RETURN_IF_ERROR(T);
  lidar->set_extrinsic(*T);
  for (const int i : ids) {
    lidar_views[lidar_id].insert(views[i]);
  }

  return {};
}

Status CalibCameraLidar::add_lidar_factors(const int lidar_id) {
  const auto &lidar = get_lidar_geometry(lidar_id);
  const auto target_points = find_target_points(lidar_id, target_margin);
  int num_views = 0;
  for (const auto &[ts, targets] : target_points) {
    for (const auto &[target_id, points] : targets) {
      if (use_view(lidar_id, ts, target_id) == false) {
        continue; // Rejected by the initial guess
      }
      // Every k-th point, at most `max_view_points` of the view: the points
      // of a scan are not independent, a dense view would outweigh the rest
      const int n = points.size();
      const int m = max_view_points;
      const int k = (m > 0 && n > m) ? (n + m - 1) / m : 1;
      const auto &target = target_geometries.at(target_id);
      double *pose = poses.at(ts).data();
      const double s = lidar_sigma;
      for (int i = 0; i < n; i += k) {
        const Vec3 &p_L = points[i];
        auto factor = LidarPlaneFactor::create(pose, target, lidar, p_L, s);
        const auto block = add_factor(*problem, factor, &loss);
        cost_functions[block.id] = block.cost;
        block_ids[factor.get()] = block.id;
        lidar_factors[lidar_id].push_back(factor);
      }
      num_views++;
    }
  }

  if (num_views < 3) {
    return STATUS_ERROR(FAILED_PRECONDITION, "Only %d lidar views!", num_views);
  }
  return {};
}

int CalibCameraLidar::add_edge_factors(const int lidar_id) {
  const auto &lidar = get_lidar_geometry(lidar_id);
  const Mat4 T_LC0 = tf_inv(tf(lidar->extrinsic));
  const Vec3 e_x = Vec3::UnitX();
  const Vec3 e_y = Vec3::UnitY();
  const std::array<Vec3, 4> normals{-e_x, e_x, -e_y, e_y};

  // The points of the boards within `init_margin`, the initial guess may be
  // off along the boards by more than `target_margin`, and cut the boards
  int num_edges = 0;
  const auto target_points = find_target_points(lidar_id, init_margin);
  for (const auto &[ts, targets] : target_points) {
    for (const auto &[target_id, points] : targets) {
      if (use_view(lidar_id, ts, target_id) == false) {
        continue; // Rejected by the initial guess
      }
      if (boards.count(target_id) == 0) {
        continue;
      }
      const auto &[min_xy, max_xy] = boards.at(target_id);

      // The edge point of a bin, its point the farthest out, is inside the
      // edge by the gap between the points, of mean 1 / (density * bin) for
      // points spread evenly. The edges move in by the gap, and their noise
      // grows with it, without the edges if the points are too sparse
      const double area = (max_xy - min_xy).prod();
      const double density = points.size() / area;
      const double gap = 1.0 / (density * edge_bin);
      if (gap > max_edge_gap) {
        continue;
      }

      // The distances of the edge points to the planes through the edges,
      // perpendicular to the board
      const auto &target = target_geometries.at(target_id);
      double *pose = poses.at(ts).data();
      const Mat4 T_C0Tj = tf(poses.at(ts)) * tf(target->extrinsic);
      const Mat4 T_LTj = T_LC0 * T_C0Tj;
      const auto edges = lidar_target_edges(points, T_LTj, edge_bin);
      const auto &min = min_xy;
      const auto &max = max_xy;
      const Vec4 offsets{-min.x(), max.x(), -min.y(), max.y()};
      const double es = std::sqrt(edge_sigma * edge_sigma + gap * gap);
      for (int side = 0; side < 4; side++) {
        const Vec3 &n = normals[side];
        const double d = offsets[side] - gap;
        for (const int i : edges[side]) {
          const Vec3 &p_L = points[i];
          auto f = LidarPlaneFactor::create(pose, target, lidar, p_L, es, n, d);
          const auto block = add_factor(*problem, f, &loss);
          cost_functions[block.id] = block.cost;
          block_ids[f.get()] = block.id;
          edge_factors[lidar_id].push_back(f);
          num_edges++;
        }
      }
    }
  }

  return num_edges;
}

/**
 * The scale of the noise of a sensor from its whitened residuals `r`, 1 if
 * the noise is right, at least `min_scale`: the median of |r|, 0.6745 for a
 * Gaussian. The residuals are smaller than the noise by the parameters fitted
 * to them, `fitted` is their number per residual. It is 1 with too few
 * residuals to tell
 */
static double noise_scale(const std::vector<double> &r,
                          const double fitted,
                          const double min_scale) {
  const double dof = r.size() * (1.0 - fitted);
  if (dof < 30.0) {
    return 1.0;
  }
  std::vector<double> r_abs;
  for (const double r_i : r) {
    r_abs.push_back(std::abs(r_i));
  }
  const double scale = median(r_abs) / 0.6745 / std::sqrt(1.0 - fitted);
  return std::max(scale, min_scale);
}

/** The scale of the noise of the LiDAR `factors`, set in the factors */
static double
reweight_lidar_factors(const std::vector<LidarPlaneFactor::Ptr> &factors,
                       const double min_sigma) {
  std::vector<double> residuals;
  double smallest = std::numeric_limits<double>::max();
  for (const auto &factor : factors) {
    double r = 0.0;
    factor->eval(factor->param_ptrs.data(), &r);
    residuals.push_back(r);
    smallest = std::min(smallest, factor->sigma);
  }

  // Of the 6 parameters of the extrinsic, the poses are from the cameras
  const double fitted = 6.0 / std::max<size_t>(factors.size(), 1);
  const double s = noise_scale(residuals, fitted, min_sigma / smallest);
  for (const auto &factor : factors) {
    factor->sigma *= s;
  }
  return s;
}

double CalibCameraLidar::reweight_factors() {
  double change = 0.0;

  // The residuals of the points of each camera that project into its image
  std::map<int, std::vector<double>> residuals;
  size_t num_residuals = 0;
  for (const auto &[_, factors] : camera_factors) {
    for (const auto &factor : factors) {
      Vec2 r;
      factor->eval(factor->param_ptrs.data(), r.data(), nullptr);
      if (factor->valid) {
        auto &camera_r = residuals[factor->camera_geometry->camera_id];
        camera_r.insert(camera_r.end(), {r.x(), r.y()});
        num_residuals += 2;
      }
    }
  }

  // The noise of the cameras, the poses of the views are fitted to them all
  size_t num_params = 6 * camera_factors.size();
  for (const auto &[camera_id, camera] : camera_geometries) {
    if (estimate_intrinsics && residuals.count(camera_id)) {
      num_params += camera->intrinsic.size();
    }
  }
  const double n = std::max<size_t>(num_residuals, 1);
  const double fitted = std::min(num_params / n, 1.0);
  for (const auto &[camera_id, r] : residuals) {
    camera_sigmas.try_emplace(camera_id, camera_sigma);
    double &sigma = camera_sigmas.at(camera_id);
    const double s = noise_scale(r, fitted, min_camera_sigma / sigma);
    sigma *= s;
    change = std::max(change, std::abs(s - 1.0));
  }
  for (const auto &[_, factors] : camera_factors) {
    for (const auto &factor : factors) {
      const int camera_id = factor->camera_geometry->camera_id;
      if (camera_sigmas.count(camera_id)) {
        const double sigma = camera_sigmas.at(camera_id);
        factor->set_covariance_matrix(sigma * sigma * Mat2::Identity());
      }
    }
  }

  // The noise of the planes and of the edges of the LiDARs
  for (const auto &[lidar_id, factors] : lidar_factors) {
    const double s = reweight_lidar_factors(factors, min_lidar_sigma);
    lidar_sigmas[lidar_id] = factors.front()->sigma;
    change = std::max(change, std::abs(s - 1.0));
  }
  for (const auto &[lidar_id, factors] : edge_factors) {
    const double s = reweight_lidar_factors(factors, min_lidar_sigma);
    edge_scales.try_emplace(lidar_id, 1.0);
    edge_scales.at(lidar_id) *= s;
    change = std::max(change, std::abs(s - 1.0));
  }

  return change;
}

/** Variance of a standard normal cut off beyond +-`k`, 1 without a cut */
static double truncated_variance(const double k) {
  if (k <= 0.0) {
    return 1.0;
  }
  const double pdf = std::exp(-0.5 * k * k) / std::sqrt(2.0 * M_PI);
  const double inside = std::erf(k / std::sqrt(2.0));
  return 1.0 - 2.0 * k * pdf / inside;
}

/** Whitened residuals of the LiDAR `factors` */
static std::vector<double>
lidar_residuals(const std::vector<LidarPlaneFactor::Ptr> &factors) {
  std::vector<double> r;
  for (const auto &factor : factors) {
    double r_i = 0.0;
    factor->eval(factor->param_ptrs.data(), &r_i);
    r.push_back(r_i);
  }
  return r;
}

/** Robust standard deviation of whitened residuals `r`, from their median */
static double robust_sigma(const std::vector<double> &r) {
  std::vector<double> r_abs;
  for (const double r_i : r) {
    r_abs.push_back(std::abs(r_i));
  }
  return r_abs.empty() ? 1.0 : median(r_abs) / 0.6745;
}

/** The noise of the camera `camera_id` [px], as weighted now */
static double camera_noise(const std::map<int, double> &sigmas,
                           const int camera_id,
                           const double sigma) {
  return sigmas.count(camera_id) ? sigmas.at(camera_id) : sigma;
}

int CalibCameraLidar::remove_outliers() {
  int removed = 0;
  auto remove = [&](const Factor *factor) {
    remove_residual_block(block_ids.at(factor));
    block_ids.erase(factor);
    removed++;
  };

  // The camera residuals, per camera, at least `min_camera_sigma`: a camera
  // that fits perfectly would lose all its residuals
  std::map<int, std::vector<double>> camera_r;
  for (const auto &[_, factors] : camera_factors) {
    for (const auto &factor : factors) {
      Vec2 r;
      factor->eval(factor->param_ptrs.data(), r.data(), nullptr);
      if (factor->valid) {
        auto &cr = camera_r[factor->camera_geometry->camera_id];
        cr.insert(cr.end(), {r.x(), r.y()});
      }
    }
  }
  std::map<int, double> camera_limit;
  for (const auto &[camera_id, r] : camera_r) {
    const double sigma = camera_noise(camera_sigmas, camera_id, camera_sigma);
    const double noise = std::max(robust_sigma(r), min_camera_sigma / sigma);
    camera_limit[camera_id] = outlier_threshold * noise;
  }
  for (auto &[_, factors] : camera_factors) {
    std::vector<CalibCameraFactor::Ptr> inliers;
    for (const auto &factor : factors) {
      Vec2 r;
      factor->eval(factor->param_ptrs.data(), r.data(), nullptr);
      const int camera_id = factor->camera_geometry->camera_id;
      const bool valid = factor->valid && camera_limit.count(camera_id);
      if (valid && r.cwiseAbs().maxCoeff() > camera_limit.at(camera_id)) {
        remove(factor.get());
      } else {
        inliers.push_back(factor);
      }
    }
    factors = inliers;
  }

  // The LiDAR residuals, per LiDAR, the planes and the edges apart, at least
  // `min_lidar_sigma`
  auto remove_lidar = [&](std::vector<LidarPlaneFactor::Ptr> &factors) {
    if (factors.empty()) {
      return;
    }
    const auto r = lidar_residuals(factors);
    const double min_r = min_lidar_sigma / factors.front()->sigma;
    const double limit = outlier_threshold * std::max(robust_sigma(r), min_r);
    std::vector<LidarPlaneFactor::Ptr> inliers;
    for (size_t i = 0; i < factors.size(); i++) {
      if (std::abs(r[i]) > limit) {
        remove(factors[i].get());
      } else {
        inliers.push_back(factors[i]);
      }
    }
    factors = inliers;
  };
  for (auto &[_, factors] : lidar_factors) {
    remove_lidar(factors);
  }
  for (auto &[_, factors] : edge_factors) {
    remove_lidar(factors);
  }

  return removed;
}

void CalibCameraLidar::set_inlier_noise() {
  const double c = truncated_variance(outlier_threshold);

  // The scale of the noise of a kind, the variance of its whitened residuals
  // corrected for the tails cut off and the parameters fitted, at least
  // `min_scale`
  auto noise_scale = [&](const std::vector<double> &r,
                         const double fitted,
                         const double min_scale) {
    if (r.size() < 30) {
      return 1.0;
    }
    double sq = 0.0;
    for (const double r_i : r) {
      sq += r_i * r_i;
    }
    const double dof = r.size() * (1.0 - std::min(fitted, 0.99));
    return std::max(std::sqrt(sq / dof / c), min_scale);
  };

  // The cameras, the poses of the views fitted to them
  std::map<int, std::vector<double>> camera_r;
  size_t num_r = 0;
  for (const auto &[_, factors] : camera_factors) {
    for (const auto &factor : factors) {
      Vec2 r;
      factor->eval(factor->param_ptrs.data(), r.data(), nullptr);
      if (factor->valid) {
        auto &cr = camera_r[factor->camera_geometry->camera_id];
        cr.insert(cr.end(), {r.x(), r.y()});
        num_r += 2;
      }
    }
  }
  const double num_views = camera_factors.size();
  const double fitted = 6.0 * num_views / std::max<size_t>(num_r, 1);
  for (const auto &[camera_id, r] : camera_r) {
    camera_sigmas.try_emplace(camera_id, camera_sigma);
    double &sigma = camera_sigmas.at(camera_id);
    sigma *= noise_scale(r, fitted, min_camera_sigma / sigma);
  }
  for (const auto &[_, factors] : camera_factors) {
    for (const auto &factor : factors) {
      const int camera_id = factor->camera_geometry->camera_id;
      if (camera_sigmas.count(camera_id)) {
        const double sigma = camera_sigmas.at(camera_id);
        factor->set_covariance_matrix(sigma * sigma * Mat2::Identity());
      }
    }
  }

  // The planes and the edges of each LiDAR, its extrinsic fitted to them
  auto scale_lidar = [&](const std::vector<LidarPlaneFactor::Ptr> &factors) {
    if (factors.empty()) {
      return 1.0;
    }
    const auto r = lidar_residuals(factors);
    const double fitted = 6.0 / r.size();
    const double min_s = min_lidar_sigma / factors.front()->sigma;
    const double s = noise_scale(r, fitted, min_s);
    for (const auto &factor : factors) {
      factor->sigma *= s;
    }
    return s;
  };
  for (const auto &[lidar_id, factors] : lidar_factors) {
    scale_lidar(factors);
    if (factors.empty() == false) {
      lidar_sigmas[lidar_id] = factors.front()->sigma;
    }
  }
  for (const auto &[lidar_id, factors] : edge_factors) {
    const double s = scale_lidar(factors);
    edge_scales.try_emplace(lidar_id, 1.0);
    edge_scales.at(lidar_id) *= s;
  }
}

SolverSummary CalibCameraLidar::optimize(const int max_iters) {
  ceres::Solver::Options options;
  options.minimizer_progress_to_stdout = verbose;
  options.max_num_iterations = max_iters;
  options.num_threads = 1;

  ceres::Solver::Summary ceres_summary;
  ceres::Solve(options, problem.get(), &ceres_summary);
  return SolverSummary{ceres_summary};
}

Status CalibCameraLidar::solve() {
  // Pre-check
  RETURN_IF_ERROR(check_data());
  if (lidar_geometries.empty()) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No lidars added!");
  }
  if (lidar_data.empty()) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No lidar data!");
  }

  // The cameras and the targets are calibrated, the intrinsics are refined
  // only with the LiDARs, the views alone barely constrain them
  for (auto &[camera_id, camera] : camera_geometries) {
    problem->SetParameterBlockConstant(camera->intrinsic.data());
    problem->SetParameterBlockConstant(camera->extrinsic.data());
  }
  for (auto &[target_id, target] : target_geometries) {
    problem->SetParameterBlockConstant(target->extrinsic.data());
  }
  // The Huber loss of the LiDAR residuals, while the extrinsics are found
  loss.Reset(new ceres::HuberLoss(huber_delta), ceres::TAKE_OWNERSHIP);

  // The views and their poses from the camera measurements
  RETURN_IF_ERROR(add_views());
  optimize(max_iters);

  // The extrinsics of the LiDARs, from the planes of the targets and the
  // edges of their boards, together: the planes alone do not constrain the
  // extrinsic along the boards if they turn about one axis only, it would
  // drift away from the initial guess
  for (const auto &[lidar_id, _] : lidar_geometries) {
    if (init_extrinsic) {
      RETURN_IF_ERROR(initialize_lidar_extrinsic(lidar_id));
    }
    RETURN_IF_ERROR(add_lidar_factors(lidar_id));
    add_edge_factors(lidar_id);
  }
  for (auto &[camera_id, camera] : camera_geometries) {
    if (estimate_intrinsics) {
      problem->SetParameterBlockVariable(camera->intrinsic.data());
    }
  }
  summary = optimize(max_iters);
  if (summary.usable == false) {
    return STATUS_ERROR(NOT_CONVERGED, "%s", summary.message.c_str());
  }

  // Again with the noise of each sensor from its residuals, until it settles
  for (int i = 0; reweight && i < max_reweights; i++) {
    const double change = reweight_factors();
    summary = optimize(max_iters);
    if (summary.usable == false) {
      return STATUS_ERROR(NOT_CONVERGED, "%s", summary.message.c_str());
    }
    if (change < reweight_tol) {
      break;
    }
  }

  // Without the outliers, least squares, and the noise of each kind of
  // residual from its inliers, the covariance is of least squares
  if (outlier_threshold > 0.0) {
    num_outliers = remove_outliers();
    loss.Reset(nullptr, ceres::TAKE_OWNERSHIP);
    summary = optimize(max_iters);
    set_inlier_noise();
    summary = optimize(max_iters);
    if (summary.usable == false) {
      return STATUS_ERROR(NOT_CONVERGED, "%s", summary.message.c_str());
    }
  }

  // The uncertainty of the extrinsics, with the noise estimated per sensor,
  // or scaled by the variance of all the residuals
  SolverSummary::Params params;
  for (auto &[lidar_id, lidar] : lidar_geometries) {
    params["lidar" + std::to_string(lidar_id)] = lidar->extrinsic.data();
  }
  const bool scale = (reweight == false && outlier_threshold <= 0.0);
  RETURN_IF_ERROR(summary.estimate_covariances(*problem, params, scale));
  if (verbose) {
    summary.print(stdout);
    print_lidar_geometries(stdout);
  }

  return {};
}

} // namespace cartesian
