#include "LidarTarget.hpp"

#include <cmath>

#include "../core/Transform.hpp"

namespace cartesian {

/*******************************************************************************
 * SEGMENTATION
 ******************************************************************************/

StatusOr<std::vector<int>> lidar_target_points(const Vec3s &points,
                                               const Mat4 &T_LT,
                                               const Vec2 &min_xy,
                                               const Vec2 &max_xy,
                                               const double margin,
                                               const double threshold,
                                               const int min_points) {
  // The points around the target at its guessed pose
  const Mat4 T_TL = tf_inv(T_LT);
  std::vector<int> near;
  Vec3s near_points;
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

Plane lidar_plane(const Vec3s &points) {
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

StatusOr<Mat4> lidar_init_extrinsic(const std::vector<Plane> &planes_C0,
                                    const std::vector<Plane> &planes_L) {
  if (planes_C0.size() != planes_L.size()) {
    const int n_C0 = planes_C0.size();
    const int n_L = planes_L.size();
    return STATUS_ERROR(INVALID_ARGUMENT, "%d vs %d planes!", n_C0, n_L);
  }

  // The normals must span the 3 dimensions for the translation
  const int n = planes_C0.size();
  MatX A(n, 3);
  VecX b(n);
  for (int i = 0; i < n; i++) {
    A.row(i) = planes_C0[i].normal.transpose();
    b(i) = planes_L[i].d - planes_C0[i].d;
  }
  const double min_sv = 0.1;
  if (n < 3 || A.jacobiSvd().singularValues()(2) < min_sv) {
    return STATUS_ERROR(FAILED_PRECONDITION, "Views of too few angles!");
  }

  // Rotation, aligns the normals (Kabsch)
  Mat3 H = Mat3::Zero();
  for (int i = 0; i < n; i++) {
    H += planes_L[i].normal * planes_C0[i].normal.transpose();
  }
  const Eigen::JacobiSVD<Mat3> svd(H,
                                   Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Mat3 U = svd.matrixU();
  const Mat3 V = svd.matrixV();
  Mat3 S = Mat3::Identity();
  S(2, 2) = (V * U.transpose()).determinant() > 0.0 ? 1.0 : -1.0;
  const Mat3 C_C0L = V * S * U.transpose();

  // Translation, least squares of the plane distances
  const Vec3 r_C0L = A.colPivHouseholderQr().solve(b);

  return tf(C_C0L, r_C0L);
}

} // namespace cartesian
