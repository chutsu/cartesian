#include "LidarTarget.hpp"

#include <cmath>
#include <limits>
#include <map>
#include <random>

#include "../core/Transform.hpp"

namespace cartesian {

/*******************************************************************************
 * SEGMENTATION
 ******************************************************************************/

StatusOr<std::vector<int>> lidar_target_points(const std::vector<Vec3> &points,
                                               const Mat4 &T_LT,
                                               const Vec2 &min_xy,
                                               const Vec2 &max_xy,
                                               const double margin,
                                               const double threshold,
                                               const int min_points) {
  // The points around the target at its guessed pose
  const Mat4 T_TL = tf_inv(T_LT);
  std::vector<int> near;
  std::vector<Vec3> near_points;
  for (size_t i = 0; i < points.size(); i++) {
    const Vec3 p_T = tf_point(T_TL, points[i]);
    const bool in_x = p_T.x() > min_xy.x() - margin;
    const bool in_y = p_T.y() > min_xy.y() - margin;
    const bool in_x_max = p_T.x() < max_xy.x() + margin;
    const bool in_y_max = p_T.y() < max_xy.y() + margin;
    if (in_x && in_y && in_x_max && in_y_max && std::abs(p_T.z()) < margin) {
      near.push_back(i);
      near_points.push_back(points[i]);
    }
  }
  if (static_cast<int>(near.size()) < min_points) {
    const int n = near.size();
    return STATUS_ERROR(NOT_FOUND, "Only %d points near the target!", n);
  }

  // The plane of the target among them
  std::vector<int> inliers;
  plane_ransac(near_points, 200, threshold, inliers);
  if (static_cast<int>(inliers.size()) < min_points) {
    const int n = inliers.size();
    return STATUS_ERROR(NOT_FOUND, "Only %d points on the target!", n);
  }

  std::vector<int> indices;
  for (const int i : inliers) {
    indices.push_back(near[i]);
  }
  return indices;
}

std::array<std::vector<int>, 4>
lidar_target_edges(const std::vector<Vec3> &points,
                   const Mat4 &T_LT,
                   const double bin,
                   const double corner) {
  // The points in the target frame, and their extent
  const Mat4 T_TL = tf_inv(T_LT);
  std::vector<Vec2> p_T;
  Vec2 min_xy = Vec2::Constant(std::numeric_limits<double>::max());
  Vec2 max_xy = -min_xy;
  for (const Vec3 &p_L : points) {
    p_T.push_back(tf_point(T_TL, p_L).head<2>());
    min_xy = min_xy.cwiseMin(p_T.back());
    max_xy = max_xy.cwiseMax(p_T.back());
  }

  // The point the farthest out of each bin of each side, by its bin. The
  // sides X_MIN and X_MAX are along y, the sides Y_MIN and Y_MAX along x
  std::array<std::map<int, int>, 4> best;
  for (size_t i = 0; i < p_T.size(); i++) {
    for (int side = 0; side < 4; side++) {
      const int a = (side < 2) ? 1 : 0; // Along the side
      const int o = 1 - a;              // Out of the side
      const double sign = (side % 2 == 0) ? -1.0 : 1.0;
      const double along = p_T[i](a);
      if (along < min_xy(a) + corner || along > max_xy(a) - corner) {
        continue;
      }

      const int k = std::floor((along - min_xy(a)) / bin);
      const auto it = best[side].find(k);
      const bool first = (it == best[side].end());
      if (first || sign * p_T[i](o) > sign * p_T[it->second](o)) {
        best[side][k] = i;
      }
    }
  }

  std::array<std::vector<int>, 4> edges;
  for (int side = 0; side < 4; side++) {
    for (const auto &[_, i] : best[side]) {
      edges[side].push_back(i);
    }
  }
  return edges;
}

/*******************************************************************************
 * PLANES
 ******************************************************************************/

Plane lidar_plane(const std::vector<Vec3> &points) {
  Plane plane = plane_refine(points);
  if (plane.d < 0.0) {
    plane.normal = -plane.normal;
    plane.d = -plane.d;
  }
  return plane;
}

Plane target_plane(const Mat4 &T_FT) {
  const Vec3 n = tf_rot(T_FT).col(2);
  const Vec3 r = tf_trans(T_FT);
  Plane plane{n, -n.dot(r)};
  if (plane.d < 0.0) {
    plane.normal = -plane.normal;
    plane.d = -plane.d;
  }
  return plane;
}

/*******************************************************************************
 * INITIALIZATION
 ******************************************************************************/

/**
 * Extrinsic T_C0L of the views `ids`, false if their normals do not span 2
 * dimensions, the translation along the directions they do not constrain is
 * the one of `r_guess`
 */
static bool solve_extrinsic(const std::vector<Plane> &planes_C0,
                            const std::vector<Plane> &planes_L,
                            const std::vector<int> &ids,
                            const Vec3 &r_guess,
                            Mat4 &T_C0L) {
  // The normals must span 2 dimensions for the rotation
  const int n = ids.size();
  if (n < 2) {
    return false;
  }
  MatX A(n, 3);
  VecX b(n);
  for (int k = 0; k < n; k++) {
    const int i = ids[k];
    A.row(k) = planes_C0[i].normal.transpose();
    b(k) = planes_L[i].d - planes_C0[i].d;
  }
  const auto thin = Eigen::ComputeThinU | Eigen::ComputeThinV;
  const Eigen::JacobiSVD<MatX> svd_A(A, thin);
  const VecX s = svd_A.singularValues();
  const double min_sv = 0.1;
  if (s.size() < 2 || s(1) < min_sv) {
    return false;
  }

  // Rotation, aligns the normals (Kabsch)
  Mat3 H = Mat3::Zero();
  for (const int i : ids) {
    H += planes_L[i].normal * planes_C0[i].normal.transpose();
  }
  const auto opts = Eigen::ComputeFullU | Eigen::ComputeFullV;
  const Eigen::JacobiSVD<Mat3> svd(H, opts);
  const Mat3 U = svd.matrixU();
  const Mat3 V = svd.matrixV();
  Mat3 S = Mat3::Identity();
  S(2, 2) = (V * U.transpose()).determinant() > 0.0 ? 1.0 : -1.0;
  const Mat3 C_C0L = V * S * U.transpose();

  // Translation, least squares of the plane distances along the directions
  // the normals constrain, and the guess along the others
  const MatX &U_A = svd_A.matrixU();
  const MatX &V_A = svd_A.matrixV();
  Vec3 r_C0L = Vec3::Zero();
  for (int k = 0; k < s.size(); k++) {
    const Vec3 v = V_A.col(k);
    if (s(k) >= min_sv) {
      r_C0L += v * U_A.col(k).dot(b) / s(k);
    } else {
      r_C0L += v * v.dot(r_guess);
    }
  }
  if (s.size() < 3) {
    const Vec3 v0 = V_A.col(0);
    const Vec3 v1 = V_A.col(1);
    const Vec3 v = v0.cross(v1);
    r_C0L += v * v.dot(r_guess);
  }

  T_C0L = tf(C_C0L, r_C0L);
  return true;
}

StatusOr<Mat4> lidar_init_extrinsic(const std::vector<Plane> &planes_C0,
                                    const std::vector<Plane> &planes_L,
                                    const Vec3 &r_guess,
                                    const double angle_threshold,
                                    const double dist_threshold,
                                    const int iterations,
                                    std::vector<int> *inliers) {
  if (planes_C0.size() != planes_L.size()) {
    const int n_C0 = planes_C0.size();
    const int n_L = planes_L.size();
    return STATUS_ERROR(INVALID_ARGUMENT, "%d vs %d planes!", n_C0, n_L);
  }

  // The views that agree with the extrinsic T_C0L
  const int n = planes_C0.size();
  const double min_cos = std::cos(angle_threshold);
  auto agree = [&](const Mat4 &T_C0L) {
    const Mat3 C_C0L = tf_rot(T_C0L);
    const Vec3 r_C0L = tf_trans(T_C0L);
    std::vector<int> ids;
    for (int i = 0; i < n; i++) {
      const Plane &p_C0 = planes_C0[i];
      const Plane &p_L = planes_L[i];
      const double cos = p_C0.normal.dot(C_C0L * p_L.normal);
      const double dist = p_C0.normal.dot(r_C0L) - (p_L.d - p_C0.d);
      if (cos > min_cos && std::abs(dist) < dist_threshold) {
        ids.push_back(i);
      }
    }
    return ids;
  };

  // RANSAC, the extrinsic of 3 random views with the most views agreeing
  std::vector<int> best;
  if (n >= 3) {
    std::mt19937 gen(0);
    std::uniform_int_distribution<> dis(0, n - 1);
    for (int k = 0; k < iterations; k++) {
      const std::vector<int> sample{dis(gen), dis(gen), dis(gen)};
      Mat4 T_C0L;
      if (!solve_extrinsic(planes_C0, planes_L, sample, r_guess, T_C0L)) {
        continue; // The same view twice, or normals that do not span
      }
      const std::vector<int> ids = agree(T_C0L);
      if (ids.size() > best.size()) {
        best = ids;
      }
    }
  }

  // Solve again from all the views that agree
  Mat4 T_C0L;
  if (!solve_extrinsic(planes_C0, planes_L, best, r_guess, T_C0L)) {
    return STATUS_ERROR(FAILED_PRECONDITION, "Views of too few angles!");
  }
  if (inliers) {
    *inliers = agree(T_C0L);
  }
  return T_C0L;
}

} // namespace cartesian
