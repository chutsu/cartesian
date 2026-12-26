#include <array>
#include <cmath>
#include <fstream>
#include <iterator>
#include <iostream>
#include <random>
#include <utility>

#include <gtest/gtest.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/sac_segmentation.h>

#include "../AssertStatus.hpp"

#include "calib/CalibCameraLidar.hpp"
#include "core/core.hpp"
#include "core/DataType.hpp"
#include "sim/SimCalib.hpp"

// Types
using PointT = pcl::PointXYZI;

namespace cartesian {

[[maybe_unused]] static std::vector<std::array<float, 4>>
load_pcd_points(const fs::path &path) {
  std::ifstream file(path, std::ios::binary);
  assert(file.is_open());

  // Parse ASCII header
  std::string line;
  int num_points = 0;
  while (std::getline(file, line)) {
    if (line.rfind("POINTS ", 0) == 0) {
      num_points = std::stoi(line.substr(7));
    } else if (line.rfind("DATA ", 0) == 0) {
      break;
    }
  }

  // Read binary data: each point is 4 consecutive float32 (x, y, z, intensity)
  std::vector<std::array<float, 4>> points(num_points);
  char *buf = reinterpret_cast<char *>(points.data());
  file.read(buf, num_points * 4 * sizeof(float));

  return points;
}

void lidar_detect_target(const pcl::PointCloud<PointT>::Ptr &pcl_in,
                         Logger &log) {
  // ---------------------------------------------------
  // 1. Intensity filter (keep high-reflectivity points)
  // ---------------------------------------------------
  const double intensity_threshold = 100.0;
  pcl::PointCloud<PointT>::Ptr cloud_filtered(new pcl::PointCloud<PointT>);
  for (const auto &pt : *pcl_in) {
    if (pt.intensity >= intensity_threshold) {
      cloud_filtered->push_back(pt);
    }
  }

  // Log high-intensity points
  {
    std::vector<Vec3> hi_points;
    std::vector<Vec3i> hi_colors;
    std::vector<double> hi_radii;
    double max_intensity = 0;
    for (const auto &pt : *cloud_filtered) {
      if (pt.intensity > max_intensity)
        max_intensity = pt.intensity;
    }
    for (const auto &pt : *cloud_filtered) {
      hi_points.emplace_back(pt.x, pt.y, pt.z);
      hi_colors.push_back(colormap::jet(pt.intensity / max_intensity));
      hi_radii.emplace_back(0.008);
    }
    log.log_points("/lidar/high_intensity", 0, hi_points, hi_colors, hi_radii);
  }

  // Sequential RANSAC: detect multiple planes
  const double plane_dist_thresh = 0.1;
  const size_t min_plane_inliers = 100;
  const int max_planes = 5;

  pcl::PointCloud<PointT>::Ptr remaining(new pcl::PointCloud<PointT>);
  *remaining = *cloud_filtered;

  std::vector<Vec3i> palette = {
      {100, 100, 255},
      {255, 100, 100},
      {100, 255, 100},
      {255, 255, 100},
      {255, 100, 255},
      {100, 255, 255},
  };

  for (int plane_id = 0; plane_id < max_planes; ++plane_id) {
    pcl::SACSegmentation<PointT> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(plane_dist_thresh);
    seg.setMaxIterations(1000);

    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coeffs(new pcl::ModelCoefficients);
    seg.setInputCloud(remaining);
    seg.segment(*inliers, *coeffs);

    const auto &indices = inliers->indices;
    if (indices.empty() || indices.size() < min_plane_inliers) {
      if (plane_id == 0)
        std::cerr << "No plane found!" << std::endl;
      break;
    }

    // Extract plane points
    pcl::ExtractIndices<PointT> extract;
    pcl::PointCloud<PointT>::Ptr plane_cloud(new pcl::PointCloud<PointT>);
    extract.setInputCloud(remaining);
    extract.setIndices(inliers);
    extract.setNegative(false);
    extract.filter(*plane_cloud);

    // Log plane coefficients
    const auto &coef = coeffs->values;
    Vec3 plane_normal = Vec3(coef[0], coef[1], coef[2]).normalized();

    // Render plane as rectangular surface
    {
      const bool along_x = std::abs(plane_normal.x()) < 0.9;
      Vec3 ref = along_x ? Vec3(1, 0, 0) : Vec3(0, 1, 0);
      Vec3 u = plane_normal.cross(ref).normalized();
      Vec3 v = plane_normal.cross(u).normalized();

      Vec3 centroid(0, 0, 0);
      for (const auto &pt : *plane_cloud)
        centroid += Vec3(pt.x, pt.y, pt.z);
      centroid /= plane_cloud->size();

      double u_min = 0, u_max = 0, v_min = 0, v_max = 0;
      bool first = true;
      for (const auto &pt : *plane_cloud) {
        Vec3 p(pt.x, pt.y, pt.z);
        Vec3 d = p - centroid;
        double du = d.dot(u), dv = d.dot(v);
        if (first) {
          u_min = u_max = du;
          v_min = v_max = dv;
          first = false;
        } else {
          u_min = std::min(u_min, du);
          u_max = std::max(u_max, du);
          v_min = std::min(v_min, dv);
          v_max = std::max(v_max, dv);
        }
      }

      const int grid_res = 20;
      std::vector<Vec3> plane_grid;
      for (int i = 0; i <= grid_res; ++i)
        for (int j = 0; j <= grid_res; ++j) {
          double fu = u_min + (u_max - u_min) * i / grid_res;
          double fv = v_min + (v_max - v_min) * j / grid_res;
          plane_grid.push_back(centroid + fu * u + fv * v);
        }
      Vec3i color = palette[plane_id % palette.size()];
      std::string prefix = "/lidar/plane_" + std::to_string(plane_id);
      const std::vector<Vec3i> colors(plane_grid.size(), color);
      const std::vector<double> radii(plane_grid.size(), 0.01);
      log.log_points(prefix + "/surface", 0, plane_grid, colors, radii);

      std::vector<Vec3> boundary = {
          centroid + u_min * u + v_min * v,
          centroid + u_max * u + v_min * v,
          centroid + u_max * u + v_max * v,
          centroid + u_min * u + v_max * v,
          centroid + u_min * u + v_min * v,
      };
      log.log_line(prefix + "/boundary", boundary, Vec3i{255, 255, 0}, 0.02);
    }

    // Log plane inlier points
    {
      std::vector<Vec3> pts;
      std::vector<Vec3i> colors;
      std::vector<double> radii;
      for (const auto &pt : *plane_cloud) {
        pts.emplace_back(pt.x, pt.y, pt.z);
        colors.push_back(colormap::jet(0.8));
        radii.emplace_back(0.01);
      }
      std::string prefix = "/lidar/plane_" + std::to_string(plane_id);
      log.log_points(prefix + "/inliers", 0, pts, colors, radii);
    }

    // Circle detection on this plane
    {
      pcl::SACSegmentation<PointT> seg_circle;
      seg_circle.setOptimizeCoefficients(true);
      seg_circle.setModelType(pcl::SACMODEL_CIRCLE3D);
      seg_circle.setMethodType(pcl::SAC_RANSAC);
      seg_circle.setDistanceThreshold(0.1);
      seg_circle.setMaxIterations(1000);
      seg_circle.setRadiusLimits(0.5, 2.0);

      pcl::PointIndices::Ptr circle_inliers(new pcl::PointIndices);
      pcl::ModelCoefficients::Ptr circle_coeffs(new pcl::ModelCoefficients);
      seg_circle.setInputCloud(plane_cloud);
      seg_circle.segment(*circle_inliers, *circle_coeffs);

      if (!circle_inliers->indices.empty()) {
        // Extract and log circle inlier points
        pcl::ExtractIndices<PointT> extract_circle;
        pcl::PointCloud<PointT>::Ptr circle_cloud(new pcl::PointCloud<PointT>);
        extract_circle.setInputCloud(plane_cloud);
        extract_circle.setIndices(circle_inliers);
        extract_circle.setNegative(false);
        extract_circle.filter(*circle_cloud);

        std::vector<Vec3> circle_pts;
        std::vector<Vec3i> circle_colors;
        std::vector<double> circle_radii;
        for (const auto &pt : *circle_cloud) {
          circle_pts.emplace_back(pt.x, pt.y, pt.z);
          circle_colors.push_back(colormap::jet(0.4));
          circle_radii.emplace_back(0.02);
        }
        std::string prefix = "/lidar/plane_" + std::to_string(plane_id);
        const std::string inliers_topic = prefix + "/circle/inliers";
        const auto &pts = circle_pts;
        log.log_points(inliers_topic, 0, pts, circle_colors, circle_radii);

        // Render circle circumference (project onto the detected plane
        // so rendering is consistent with the plane surface)
        const auto &c = circle_coeffs->values;
        Vec3 circle_center(c[0], c[1], c[2]);
        Vec3 circle_normal(c[3], c[4], c[5]);
        double radius = c[6];

        // Project circle center onto the detected plane
        double plane_norm = Vec3(coef[0], coef[1], coef[2]).norm();
        double dist = plane_normal.dot(circle_center) + coef[3] / plane_norm;
        Vec3 center = circle_center - dist * plane_normal;

        Vec3 circle_normal_n = circle_normal.normalized();
        const bool along_x = std::abs(circle_normal_n.x()) < 0.9;
        Vec3 ref = along_x ? Vec3(1, 0, 0) : Vec3(0, 1, 0);
        Vec3 u = circle_normal_n.cross(ref).normalized();
        Vec3 v = circle_normal_n.cross(u).normalized();
        const int num_segments = 64;
        std::vector<Vec3> circle_line;
        for (int i = 0; i <= num_segments; ++i) {
          double theta = 2.0 * M_PI * i / num_segments;
          const Vec3 dir = std::cos(theta) * u + std::sin(theta) * v;
          circle_line.push_back(center + radius * dir);
        }
        const std::string topic = prefix + "/circle/rendered";
        log.log_line(topic, circle_line, Vec3i{0, 255, 0}, 0.015);
      }
    }

    // Remove plane inliers for next iteration
    pcl::PointCloud<PointT>::Ptr next(new pcl::PointCloud<PointT>);
    extract.setNegative(true);
    extract.filter(*next);
    remaining = next;
  }
}

// TEST(CalibCameraLidar, test) {
//   const auto pcd_path = fs::path("/home/chutsu/camera_lidar_va_observations/"
//                                  "velodyne_points/1690418045700958976.pcd");
//
//   // const auto pcd_points = load_pcd_points(pcd_path);
//   //
//   // std::vector<Vec3> points_3d;
//   // std::vector<Vec3i> points_colors;
//   // std::vector<double> points_radii;
//   // for (const auto pt : pcd_points) {
//   //   const auto x = pt[0];
//   //   const auto y = pt[1];
//   //   const auto z = pt[2];
//   //   const auto intensity = pt[3] / 255.0;
//   //
//   //   points_3d.emplace_back(x, y, z);
//   //   points_colors.push_back(colormap::jet(intensity));
//   //   points_radii.emplace_back(0.01);
//   // }
//   //
//   // Logger log;
//   // log.log_points("/lidar", 0, points_3d, points_colors, points_radii);
//
//   Logger log;
//
//   // -----------------------------
//   // Load point cloud
//   // -----------------------------
//   pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);
//   if (pcl::io::loadPCDFile<PointT>(pcd_path, *cloud) == -1) {
//     PCL_ERROR("Couldn't read file\n");
//   }
//   std::cout << "Loaded " << cloud->size() << " points" << std::endl;
//
//   // Log full lidar point cloud (color by intensity)
//   {
//     std::vector<Vec3> all_points;
//     std::vector<Vec3i> all_colors;
//     std::vector<double> all_radii;
//     double max_intensity = 0;
//     for (const auto &pt : *cloud) {
//       if (pt.intensity > max_intensity)
//         max_intensity = pt.intensity;
//     }
//     for (const auto &pt : *cloud) {
//       all_points.emplace_back(pt.x, pt.y, pt.z);
//       all_colors.push_back(colormap::jet(pt.intensity / max_intensity));
//       all_radii.emplace_back(0.005);
//     }
//     log.log_points("/lidar/points", 0, all_points, all_colors, all_radii);
//   }
//
//   lidar_detect_target(cloud, log);
// }

/** The rectangle of the points of `target`, with a `border` */
static std::pair<Vec2, Vec2> target_rect(const CalibTargetGeometry &target,
                                         const double border) {
  Vec2 min_xy = Vec2::Constant(1e9);
  Vec2 max_xy = -min_xy;
  for (const auto &[_, p] : target.points) {
    min_xy = min_xy.cwiseMin(p.head<2>());
    max_xy = max_xy.cwiseMax(p.head<2>());
  }
  return {min_xy - Vec2::Constant(border), max_xy + Vec2::Constant(border)};
}

/** Add the cameras, the targets and the camera measurements of `sim` */
static void setup_calib(const SimCalib &sim, CalibCameraLidar &calib) {
  for (const auto &[camera_id, c] : sim.cameras) {
    const auto model = c.camera_model->type();
    const auto &res = c.resolution;
    const auto &ext = c.extrinsic;
    ASSERT_OK(calib.add_camera(camera_id, model, res, c.intrinsic, ext));
  }
  for (const auto &[_, config] : sim.target_configs) {
    calib.add_target(config, tf_vec());
  }
  const Timeline timeline = sim.get_timeline();
  for (const auto &ts : timeline.timestamps) {
    for (const auto &event : timeline.getEvents(ts)) {
      if (auto target = dynamic_cast<CalibTargetEvent *>(event)) {
        const auto &calib_target = target->calib_target;
        calib.add_camera_measurement(ts, target->camera_id, calib_target);
      }
    }
  }
}

/** The error of the extrinsic of `lidar_id` [deg] and [m] */
static std::pair<double, double> extrinsic_error(CalibCameraLidar &calib,
                                                 const Mat4 &T_C0L) {
  const Mat4 T_C0L_est = tf(calib.get_lidar_geometry(0)->extrinsic);
  const Mat4 dT = tf_inv(T_C0L) * T_C0L_est;
  const double angle = Eigen::AngleAxisd(tf_rot(dT)).angle();
  return {rad2deg(angle), tf_trans(dT).norm()};
}

/**
 * Check the uncertainty of the extrinsic of LiDAR 0: the error of each axis
 * of the tangent space, [dr, dalpha], within 4 of its standard deviations
 */
static void check_uncertainty(const CalibCameraLidar &calib,
                              const Mat4 &T_C0L) {
  const Mat4 T_C0L_est = tf(calib.lidar_geometries.at(0)->extrinsic);
  const Vec3 dr = tf_trans(T_C0L_est) - tf_trans(T_C0L);
  const Mat3 dC = tf_rot(T_C0L).transpose() * tf_rot(T_C0L_est);
  const Eigen::AngleAxisd aa{dC};
  const Vec3 dalpha = aa.angle() * aa.axis();

  Vec6 error;
  error << dr, dalpha;
  const VecX sigma = calib.summary.get_sigma("lidar0");
  ASSERT_EQ(sigma.size(), 6);
  for (int i = 0; i < 6; i++) {
    ASSERT_GT(sigma(i), 0.0);
    ASSERT_LT(std::abs(error(i)), 4.0 * sigma(i));
  }
}

/** A guess of the extrinsic 10 cm and a few degrees off */
static Vec7 extrinsic_guess(const Mat4 &T_C0L) {
  const Vec3 drpy = deg2rad(Vec3{3.0, -3.0, 3.0});
  const Mat4 dT = tf(euler321(drpy), Vec3{0.1, -0.05, 0.05});
  return tf_vec(T_C0L * dT);
}

/**
 * A camera calibration simulated, still snapshots of the target, the camera
 * within `spread` [m] of the center of the target, at `depth_offset` +-
 * `depth` / 2 [m] from it, with a LiDAR at T_C0L seeing `num_points` on the
 * board of the target and 500 on a wall behind it
 */
struct SimCameraLidar {
  SimCalib sim;
  Mat4 T_C0L = tf(euler321(Vec3{0.1, -0.15, 0.05}), Vec3{0.08, -0.12, 0.05});
  Vec2 board_min; ///< Board, the target points and a 5 cm border
  Vec2 board_max;
  std::map<timestamp_t, LidarScan::Ptr> scans;

  SimCameraLidar(const double spread = 1.0,
                 const int num_points = 500,
                 const double depth = 0.3,
                 const double depth_offset = 1.0) {
    const int nz = (depth > 1.0) ? 4 : 2;
    const double d = depth;
    const double d0 = depth_offset;
    sim.sim_camera_calib(10.0, spread, spread, d, d0, 3, 3, nz);
    const auto [min_xy, max_xy] = target_rect(sim.targets.at(0), 0.05);
    board_min = min_xy;
    board_max = max_xy;

    // A scan 10 ms after each image, of the target and of a wall behind it
    std::mt19937 gen(0);
    std::uniform_real_distribution<double> ux(min_xy.x(), max_xy.x());
    std::uniform_real_distribution<double> uy(min_xy.y(), max_xy.y());
    std::uniform_real_distribution<double> wall(-2.0, 3.0);
    std::normal_distribution<double> noise(0.0, 0.005);
    const Mat4 T_WT0 = sim.target_poses.at(0);
    for (const auto &[ts, T_WC0] : sim.camera_poses) {
      const Mat4 T_LT0 = tf_inv(T_C0L) * tf_inv(T_WC0) * T_WT0;
      auto scan = std::make_shared<LidarScan>();
      scan->ts = ts + 10000000;
      for (int i = 0; i < num_points; i++) {
        const Vec3 p_T{ux(gen), uy(gen), noise(gen)};
        scan->add(scan->ts + i * 10, tf_point(T_LT0, p_T));
      }
      for (int i = 0; i < 500; i++) {
        const Vec3 p_T{wall(gen), wall(gen), -1.0 + noise(gen)};
        const Vec3 p_L = tf_point(T_LT0, p_T);
        scan->add(scan->ts + (num_points + i) * 10, p_L);
      }
      scans[scan->ts] = scan;
    }
  }
};

/**
 * A camera calibration simulated with motion: the camera is still for 1 s at
 * each pose and moves to the next pose in 0.5 s, at 10 Hz, and a LiDAR at
 * T_C0L scans at 10 Hz, each point at the pose of its time
 */
struct SimMovingCameraLidar {
  SimCalib sim;
  Mat4 T_C0L = tf(euler321(Vec3{0.1, -0.15, 0.05}), Vec3{0.08, -0.12, 0.05});
  std::map<timestamp_t, Mat4> knots; ///< Poses T_WC0, interpolated between
  std::vector<std::pair<timestamp_t, timestamp_t>> dwells; ///< Still times
  std::map<timestamp_t, LidarScan::Ptr> scans;

  /** The pose T_WC0 at `ts`, interpolated between the knots */
  Mat4 pose_at(const timestamp_t ts) const {
    const auto b = knots.lower_bound(ts);
    if (b == knots.begin()) {
      return b->second;
    }
    if (b == knots.end()) {
      return std::prev(b)->second;
    }
    const auto a = std::prev(b);
    const double alpha = double(ts - a->first) / double(b->first - a->first);
    const Quat q_a{tf_rot(a->second)};
    const Quat q_b{tf_rot(b->second)};
    const Vec3 r_a = tf_trans(a->second);
    const Vec3 r_b = tf_trans(b->second);
    const Quat q = q_a.slerp(alpha, q_b);
    return tf(q.toRotationMatrix(), (1.0 - alpha) * r_a + alpha * r_b);
  }

  SimMovingCameraLidar() {
    // The poses of the snapshots, still for 1 s each, then 0.5 s of motion
    sim.sim_camera_calib(10.0, 1.0, 1.0, 0.3, 1.0, 3, 3, 2);
    const timestamp_t still = 1000000000;
    const timestamp_t move = 500000000;
    timestamp_t t = 0;
    for (const auto &[_, T_WC0] : sim.camera_poses) {
      knots[t] = T_WC0;
      knots[t + still] = T_WC0;
      dwells.emplace_back(t, t + still);
      t += still + move;
    }
    const timestamp_t t_end = t - move;

    // The images at 10 Hz along the motion
    const timestamp_t dt = 100000000;
    sim.camera_poses.clear();
    sim.camera_views.clear();
    for (timestamp_t ts = 0; ts <= t_end; ts += dt) {
      sim.camera_poses[ts] = pose_at(ts);
    }
    sim.simulate_camera_views();

    // The scans at 10 Hz, 30 ms after the images, a point every 250 us
    const auto [min_xy, max_xy] = target_rect(sim.targets.at(0), 0.05);
    std::mt19937 gen(0);
    std::uniform_real_distribution<double> ux(min_xy.x(), max_xy.x());
    std::uniform_real_distribution<double> uy(min_xy.y(), max_xy.y());
    std::uniform_real_distribution<double> wall(-2.0, 3.0);
    std::normal_distribution<double> noise(0.0, 0.005);
    const Mat4 T_WT0 = sim.target_poses.at(0);
    const Mat4 T_LC0 = tf_inv(T_C0L);
    for (timestamp_t ts = 30000000; ts <= t_end; ts += dt) {
      auto scan = std::make_shared<LidarScan>();
      scan->ts = ts;
      for (int i = 0; i < 400; i++) {
        const timestamp_t ts_i = ts + i * 250000;
        const Mat4 T_LT0 = T_LC0 * tf_inv(pose_at(ts_i)) * T_WT0;
        const bool on_target = (i % 2 == 0);
        const Vec3 p_target{ux(gen), uy(gen), noise(gen)};
        const Vec3 p_wall{wall(gen), wall(gen), -1.0 + noise(gen)};
        const Vec3 p_T = on_target ? p_target : p_wall;
        scan->add(ts_i, tf_point(T_LT0, p_T));
      }
      scans[ts] = scan;
    }
  }
};

TEST(CalibCameraLidar, solve_sim) {
  SimCameraLidar sim;
  CalibCameraLidar calib;
  calib.still_duration = 0.0; // Every image is a view
  setup_calib(sim.sim, calib);
  calib.add_lidar(0, extrinsic_guess(sim.T_C0L));
  for (const auto &[_, scan] : sim.scans) {
    calib.add_lidar_measurement(0, scan);
  }
  ASSERT_OK(calib.solve());

  // The extrinsic within 0.1 degrees and 2 mm
  const auto [angle, dist] = extrinsic_error(calib, sim.T_C0L);
  ASSERT_LT(angle, 0.1);
  ASSERT_LT(dist, 0.002);
  ASSERT_GT(calib.lidar_factors.at(0).size(), 0);
  check_uncertainty(calib, sim.T_C0L);
}

TEST(CalibCameraLidar, find_still_views) {
  SimMovingCameraLidar sim;
  CalibCameraLidar calib;
  setup_calib(sim.sim, calib);
  ASSERT_OK(calib.add_views());

  // A view per pose, within the time the camera is still
  ASSERT_EQ(calib.view_intervals.size(), sim.dwells.size());
  size_t k = 0;
  for (const auto &[ts, interval] : calib.view_intervals) {
    const auto &[start, end] = interval;
    const auto &[dwell_start, dwell_end] = sim.dwells[k++];
    ASSERT_GE(start, dwell_start);
    ASSERT_LE(end, dwell_end);
    ASSERT_GE(end - start, 500000000);
    ASSERT_TRUE(start <= ts && ts <= end);
  }
  ASSERT_EQ(calib.poses.size(), sim.dwells.size());
}

TEST(CalibCameraLidar, solve_moving_sim) {
  SimMovingCameraLidar sim;
  CalibCameraLidar calib;
  setup_calib(sim.sim, calib);
  calib.add_lidar(0, extrinsic_guess(sim.T_C0L));
  for (const auto &[_, scan] : sim.scans) {
    calib.add_lidar_measurement(0, scan);
  }
  ASSERT_OK(calib.solve());

  // The merged scans of a still view, 10 scans of 200 target points
  const timestamp_t ts = calib.view_intervals.begin()->first;
  ASSERT_GT(calib.get_view_scan(0, ts)->points.size(), 1500);

  // The extrinsic within 0.1 degrees and 2 mm
  const auto [angle, dist] = extrinsic_error(calib, sim.T_C0L);
  ASSERT_LT(angle, 0.1);
  ASSERT_LT(dist, 0.002);
  check_uncertainty(calib, sim.T_C0L);
}

/** Calibrate with the snapshots of `sim`, with its board if `board` */
static void solve_snapshots(SimCameraLidar &sim,
                            const bool board,
                            CalibCameraLidar &calib) {
  calib.still_duration = 0.0;
  setup_calib(sim.sim, calib);
  calib.add_lidar(0, extrinsic_guess(sim.T_C0L));
  if (board) {
    calib.add_board(0, sim.board_min, sim.board_max);
  }
  for (const auto &[_, scan] : sim.scans) {
    calib.add_lidar_measurement(0, scan);
  }
  ASSERT_OK(calib.solve());
}

TEST(CalibCameraLidar, solve_board_edges) {
  // Views of the target at nearly the same angle, from the guess, the planes
  // barely constrain the extrinsic along the board, the edges of dense
  // points do
  SimCameraLidar sim(0.02, 8000);
  CalibCameraLidar planes;
  CalibCameraLidar edges;
  planes.init_extrinsic = false;
  edges.init_extrinsic = false;
  solve_snapshots(sim, false, planes);
  solve_snapshots(sim, true, edges);
  ASSERT_GT(edges.edge_factors.at(0).size(), 0);

  const auto [planes_angle, planes_dist] = extrinsic_error(planes, sim.T_C0L);
  const auto [edges_angle, edges_dist] = extrinsic_error(edges, sim.T_C0L);
  ASSERT_LT(edges_angle, 0.1);
  ASSERT_LT(edges_dist, 0.001);
  ASSERT_LT(edges_dist, 0.5 * planes_dist);

  // The edges constrain the extrinsic along the board, its uncertainty is
  // smaller. With the planes the errors are within the uncertainty, with the
  // edges it is optimistic, the gaps of their points are not Gaussian
  check_uncertainty(planes, sim.T_C0L);
  const VecX planes_sigma = planes.summary.get_sigma("lidar0");
  const VecX edges_sigma = edges.summary.get_sigma("lidar0");
  ASSERT_LT(edges_sigma.norm(), 0.5 * planes_sigma.norm());
}

TEST(CalibCameraLidar, max_view_points) {
  // At most 500 points of each view of 2000, as accurate
  SimCameraLidar sim(1.0, 2000);
  CalibCameraLidar calib;
  calib.max_view_points = 500;
  solve_snapshots(sim, false, calib);
  const size_t num_views = calib.lidar_views.at(0).size();
  ASSERT_LE(calib.lidar_factors.at(0).size(), 500 * num_views);
  ASSERT_GT(calib.lidar_factors.at(0).size(), 400 * num_views);
  const auto [angle, dist] = extrinsic_error(calib, sim.T_C0L);
  ASSERT_LT(angle, 0.1);
  ASSERT_LT(dist, 0.002);
}

TEST(CalibCameraLidar, estimate_intrinsics) {
  // Focal lengths 1% off, views from 1 to 4 m: refined with the LiDAR, the
  // intrinsics and the extrinsic are closer to the truth
  SimCameraLidar sim(1.0, 2000, 3.0, 2.5);
  CalibCameraLidar fixed_off;
  CalibCameraLidar refined_off;
  refined_off.estimate_intrinsics = true;
  for (auto calib : {&fixed_off, &refined_off}) {
    calib->camera_sigma = 0.3;
    calib->still_duration = 0.0;
    setup_calib(sim.sim, *calib);
    for (auto &[_, camera] : calib->camera_geometries) {
      camera->intrinsic(0) *= 1.01;
      camera->intrinsic(1) *= 1.01;
    }
    calib->add_lidar(0, extrinsic_guess(sim.T_C0L));
    for (const auto &[_, scan] : sim.scans) {
      calib->add_lidar_measurement(0, scan);
    }
    ASSERT_OK(calib->solve());
  }

  const double fx = sim.sim.cameras.at(0).intrinsic(0);
  const double fx_fixed = fixed_off.camera_geometries.at(0)->intrinsic(0);
  const double fx_refined = refined_off.camera_geometries.at(0)->intrinsic(0);
  ASSERT_NEAR(fx_fixed, 1.01 * fx, 1e-9);
  ASSERT_LT(std::abs(fx_refined - fx), 0.2 * std::abs(fx_fixed - fx));

  const auto [fixed_angle, fixed_dist] = extrinsic_error(fixed_off, sim.T_C0L);
  const auto [angle, dist] = extrinsic_error(refined_off, sim.T_C0L);
  ASSERT_LT(dist, 0.5 * fixed_dist);
  ASSERT_LT(dist, 0.003);
  ASSERT_LT(angle, 0.1);
}

/** Add Gaussian noise of `sigma` [px] to the target points of `sim` */
static void add_pixel_noise(SimCalib &sim, const double sigma) {
  std::mt19937 gen(1);
  std::normal_distribution<double> noise(0.0, sigma);
  for (auto &[ts, cameras] : sim.camera_views) {
    for (auto &[camera_id, targets] : cameras) {
      for (auto &[target_id, target] : targets) {
        for (auto &[_, z] : target->keypoints) {
          z += Vec2{noise(gen), noise(gen)};
        }
      }
    }
  }
}

TEST(CalibCameraLidar, reweight) {
  // Noise of 0.3 px and 5 mm, the initial noises wrong in opposite ways: the
  // noises estimated are the real ones, and the result does not depend on the
  // initial ones
  SimCameraLidar sim;
  add_pixel_noise(sim.sim, 0.3);
  CalibCameraLidar a;
  CalibCameraLidar b;
  a.camera_sigma = 3.0;
  a.lidar_sigma = 0.002;
  b.camera_sigma = 0.1;
  b.lidar_sigma = 0.05;
  for (auto calib : {&a, &b}) {
    calib->reweight = true;
    solve_snapshots(sim, false, *calib);
    for (const auto &[_, sigma] : calib->camera_sigmas) {
      ASSERT_NEAR(sigma, 0.3, 0.02);
    }
    ASSERT_NEAR(calib->lidar_sigmas.at(0), 0.005, 0.0003);
    ASSERT_NEAR(calib->summary.reduced_chi2, 1.0, 0.1);
    check_uncertainty(*calib, sim.T_C0L);
  }
  const VecX sigma_a = a.summary.get_sigma("lidar0");
  const VecX sigma_b = b.summary.get_sigma("lidar0");
  ASSERT_LT((sigma_a - sigma_b).norm(), 0.05 * sigma_a.norm());
  const Mat4 T_a = tf(a.get_lidar_geometry(0)->extrinsic);
  const auto [angle, dist] = extrinsic_error(b, T_a);
  ASSERT_LT(angle, 0.005);
  ASSERT_LT(dist, 0.0001);
}

TEST(CalibCameraLidar, reweight_limits) {
  // Without pixel noise, the noise of the cameras is the smallest allowed
  SimCameraLidar sim;
  CalibCameraLidar calib;
  calib.reweight = true;
  solve_snapshots(sim, false, calib);
  ASSERT_FALSE(calib.camera_sigmas.empty());
  for (const auto &[_, sigma] : calib.camera_sigmas) {
    ASSERT_NEAR(sigma, calib.min_camera_sigma, 1e-9);
  }

  // Off, the default, the noises are the ones of the settings
  CalibCameraLidar fixed;
  solve_snapshots(sim, false, fixed);
  ASSERT_TRUE(fixed.camera_sigmas.empty());
  ASSERT_TRUE(fixed.lidar_sigmas.empty());
  const auto &factor = fixed.lidar_factors.at(0).front();
  ASSERT_EQ(factor->sigma, fixed.lidar_sigma);
}

TEST(CalibCameraLidar, remove_outliers) {
  // 3% of the board points of each scan 2.5 cm off the board, 5 times the
  // noise of 5 mm, within the 3 cm of the plane of the points of a board:
  // removed, the noise of the planes is the one simulated
  SimCameraLidar sim(1.0, 2000);
  std::mt19937 gen(3);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  const Mat4 T_WT0 = sim.sim.target_poses.at(0);
  int num_injected = 0;
  for (auto &[ts, scan] : sim.scans) {
    const Mat4 T_WC0 = sim.sim.camera_poses.at(ts - 10000000);
    const Mat4 T_LT0 = tf_inv(sim.T_C0L) * tf_inv(T_WC0) * T_WT0;
    const Vec3 n_L = tf_rot(T_LT0).col(2);
    for (int i = 0; i < 2000; i++) {
      if (u(gen) < 0.03) {
        scan->points[i] += 0.025 * n_L;
        num_injected++;
      }
    }
  }

  CalibCameraLidar calib;
  calib.outlier_threshold = 3.0;
  solve_snapshots(sim, false, calib);
  ASSERT_GT(calib.num_outliers, 0.5 * num_injected);
  ASSERT_LT(calib.num_outliers, 2.0 * num_injected);
  ASSERT_NEAR(calib.lidar_sigmas.at(0), 0.005, 0.001);
  const auto [angle, dist] = extrinsic_error(calib, sim.T_C0L);
  ASSERT_LT(angle, 0.1);
  ASSERT_LT(dist, 0.002);
  check_uncertainty(calib, sim.T_C0L);
}

TEST(CalibCameraLidar, solve_sparse_edges) {
  // The edges of sparse points are inside the board by centimeters, without
  // the edge residuals the result is the one of the planes
  SimCameraLidar sim;
  CalibCameraLidar planes;
  CalibCameraLidar edges;
  solve_snapshots(sim, false, planes);
  solve_snapshots(sim, true, edges);
  ASSERT_EQ(edges.edge_factors.count(0), 0);

  const auto [planes_angle, planes_dist] = extrinsic_error(planes, sim.T_C0L);
  const auto [edges_angle, edges_dist] = extrinsic_error(edges, sim.T_C0L);
  ASSERT_NEAR(edges_angle, planes_angle, 1e-9);
  ASSERT_NEAR(edges_dist, planes_dist, 1e-9);
}

TEST(CalibCameraLidar, solve_errors) {
  SimCameraLidar sim;

  // No LiDAR
  {
    CalibCameraLidar calib;
    setup_calib(sim.sim, calib);
    ASSERT_EQ(calib.solve().code, Status::FAILED_PRECONDITION);
  }

  // No still views in snapshots 100 ms apart
  {
    CalibCameraLidar calib;
    setup_calib(sim.sim, calib);
    calib.add_lidar(0, tf_vec(sim.T_C0L));
    for (const auto &[_, scan] : sim.scans) {
      calib.add_lidar_measurement(0, scan);
    }
    ASSERT_EQ(calib.solve().code, Status::FAILED_PRECONDITION);
  }

  // Scans too far in time from the images
  {
    CalibCameraLidar calib;
    calib.still_duration = 0.0;
    setup_calib(sim.sim, calib);
    calib.add_lidar(0, tf_vec(sim.T_C0L));
    for (const auto &[ts, scan] : sim.scans) {
      auto late = std::make_shared<LidarScan>(*scan);
      late->ts = ts + 1000000000000;
      calib.add_lidar_measurement(0, late);
    }
    ASSERT_EQ(calib.solve().code, Status::FAILED_PRECONDITION);
  }
}

} // namespace cartesian
