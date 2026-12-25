#include "LidarTarget.hpp"

#include <cmath>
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

/** Extrinsic T_C0L of the views `ids`, false if their normals do not span */
static bool solve_extrinsic(const std::vector<Plane> &planes_C0,
                            const std::vector<Plane> &planes_L,
                            const std::vector<int> &ids,
                            Mat4 &T_C0L) {
  // The normals must span the 3 dimensions for the translation
  const int n = ids.size();
  MatX A(n, 3);
  VecX b(n);
  for (int k = 0; k < n; k++) {
    const int i = ids[k];
    A.row(k) = planes_C0[i].normal.transpose();
    b(k) = planes_L[i].d - planes_C0[i].d;
  }
  const double min_sv = 0.1;
  if (n < 3 || A.jacobiSvd().singularValues()(2) < min_sv) {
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

  // Translation, least squares of the plane distances
  const Vec3 r_C0L = A.colPivHouseholderQr().solve(b);

  T_C0L = tf(C_C0L, r_C0L);
  return true;
}

StatusOr<Mat4> lidar_init_extrinsic(const std::vector<Plane> &planes_C0,
                                    const std::vector<Plane> &planes_L,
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
      if (!solve_extrinsic(planes_C0, planes_L, sample, T_C0L)) {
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
  if (!solve_extrinsic(planes_C0, planes_L, best, T_C0L)) {
    return STATUS_ERROR(FAILED_PRECONDITION, "Views of too few angles!");
  }
  if (inliers) {
    *inliers = agree(T_C0L);
  }
  return T_C0L;
}

} // namespace cartesian
