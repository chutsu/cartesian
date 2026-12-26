#include "CalibCameraLidar.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "../core/Geometry.hpp"
#include "../core/Transform.hpp"
#include "../lidar/LidarTarget.hpp"

namespace cartesian {

////////////////////////////////////////////////////////////////////////////////
// VIEW METHODS                                                               //
////////////////////////////////////////////////////////////////////////////////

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

CalibCameraLidar::TargetPoints
CalibCameraLidar::find_target_points(const int lidar_id, const double margin) {
  const Mat4 T_LC0 = tf_inv(tf(get_lidar_geometry(lidar_id)->extrinsic));

  TargetPoints target_points;
  for (const auto &[ts, pose] : poses) {
    const auto scan = find_scan(lidar_id, ts);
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

Status CalibCameraLidar::initialize_lidar_extrinsic(const int lidar_id) {
  // The planes of the targets from the cameras and from the LiDAR
  std::vector<Plane> planes_C0;
  std::vector<Plane> planes_L;
  const auto target_points = find_target_points(lidar_id, init_margin);
  for (const auto &[ts, targets] : target_points) {
    for (const auto &[target_id, points] : targets) {
      const auto &target = target_geometries.at(target_id);
      const Mat4 T_C0Tj = tf(poses.at(ts)) * tf(target->extrinsic);
      planes_C0.push_back(target_plane(T_C0Tj));
      planes_L.push_back(lidar_plane(points));
    }
  }

  // The extrinsic of the views that agree, the others are dropped when the
  // targets are found again with the extrinsic, within `target_margin`
  const auto &p_C0 = planes_C0;
  const auto &p_L = planes_L;
  const double angle = deg2rad(5.0);
  const double dist = 0.05;
  const Vec3 r = Vec3::Zero();
  const auto T_C0L = lidar_init_extrinsic(p_C0, p_L, r, angle, dist, 200);
  RETURN_IF_ERROR(T_C0L);
  get_lidar_geometry(lidar_id)->set_extrinsic(*T_C0L);

  return {};
}

Status CalibCameraLidar::add_lidar_factors(const int lidar_id) {
  const auto &lidar = get_lidar_geometry(lidar_id);
  const auto target_points = find_target_points(lidar_id, target_margin);
  int num_views = 0;
  for (const auto &[ts, targets] : target_points) {
    for (const auto &[target_id, points] : targets) {
      const auto &target = target_geometries.at(target_id);
      double *pose = poses.at(ts).data();
      const double s = lidar_sigma;
      for (const Vec3 &p_L : points) {
        auto factor = LidarPlaneFactor::create(pose, target, lidar, p_L, s);
        const auto block = add_factor(*problem, factor, &huber_loss);
        cost_functions[block.id] = block.cost;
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

Status CalibCameraLidar::solve() {
  // Pre-check
  RETURN_IF_ERROR(check_data());
  if (lidar_geometries.empty()) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No lidars added!");
  }
  if (lidar_data.empty()) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No lidar data!");
  }

  // The cameras and the targets are calibrated
  for (auto &[camera_id, camera] : camera_geometries) {
    problem->SetParameterBlockConstant(camera->intrinsic.data());
    problem->SetParameterBlockConstant(camera->extrinsic.data());
  }
  for (auto &[target_id, target] : target_geometries) {
    problem->SetParameterBlockConstant(target->extrinsic.data());
  }

  // The poses of the views from the camera measurements
  std::map<timestamp_t, std::map<int, CalibTarget::Map>> viewsets;
  for (const auto &[camera_id, measurements] : camera_data) {
    for (const auto &[ts, targets] : measurements) {
      for (const auto &[target_id, target] : targets) {
        viewsets[ts][camera_id][target_id] = target;
      }
    }
  }
  for (const auto &[ts, viewset] : viewsets) {
    add_view(viewset);
  }
  if (poses.empty()) {
    return STATUS_ERROR(FAILED_PRECONDITION, "No target seen by a camera!");
  }
  optimize(max_iters);

  // The extrinsics of the LiDARs
  for (const auto &[lidar_id, _] : lidar_geometries) {
    if (init_extrinsic) {
      RETURN_IF_ERROR(initialize_lidar_extrinsic(lidar_id));
    }
    RETURN_IF_ERROR(add_lidar_factors(lidar_id));
  }
  const auto summary = optimize(max_iters);
  if (verbose) {
    std::cout << summary.FullReport() << std::endl << std::endl;
    print_lidar_geometries(stdout);
  }
  if (summary.IsSolutionUsable() == false) {
    return STATUS_ERROR(NOT_CONVERGED, "%s", summary.message.c_str());
  }

  return {};
}

} // namespace cartesian
