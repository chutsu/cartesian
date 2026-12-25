#pragma once

/**
 * Plane: planes in Hessian normal form, n * x + d = 0, through points or fit
 * to a point cloud.
 *
 * Contents:
 *
 * - Planes:
 *   - `Plane`: Plane in Hessian normal form, n * x + d = 0
 *
 * - Fitting:
 *   - `plane_ransac`: Fit a plane to points with outliers
 *   - `plane_refine`: Least squares plane through inliers
 *
 * Examples:
 *
 *     const Plane plane{p1, p2, p3};   // Through three points
 *     plane.dist(p);                   // Distance of p to the plane
 *
 *     // Fit to a point cloud with outliers, then refine with the inliers
 *     std::vector<int> inliers;
 *     const Plane fit = plane_ransac(points, 100, 0.01, inliers);
 *     std::vector<Vec3> inlier_points;
 *     for (const int i : inliers) {
 *       inlier_points.push_back(points[i]);
 *     }
 *     const Plane refined = plane_refine(inlier_points);
 */
#include "DataType.hpp"

namespace cartesian {

struct Logger;

/*******************************************************************************
 * PLANES
 ******************************************************************************/

/**
 * Plane represented in Hessian normal form: n * x + d = 0.
 *
 * The plane consists of a unit normal `n` pointing away from the origin and a
 * signed distance `d` such that for any point `x` on the plane, `n * x + d =
 * 0`.
 *
 *     const Plane plane{Vec3{0.0, 0.0, 1.0}, -2.0}; // The plane z = 2
 *     plane.dist(Vec3{1.0, 1.0, 5.0});               // 3
 *
 *     const Plane through{p1, p2, p3}; // Through three points
 */
struct Plane {
  Vec3 normal{0.0, 0.0, 0.0};
  double d = 0.0;

  Plane() = default;
  Plane(const Vec3 &normal_, const double d_);
  Plane(const Vec3 &p1, const Vec3 &p2, const Vec3 &p3);

  /** Signed distance of point `p` from the plane. Always non-negative. */
  double dist(const Vec3 &p) const;
};

/*******************************************************************************
 * FITTING
 ******************************************************************************/

/**
 * Fit a plane to `pts` using RANSAC.
 *
 * @param pts            Input point cloud.
 * @param iterations     Number of RANSAC iterations.
 * @param threshold      Inlier threshold (distance from plane).
 * @param best_inliers   Output list of inlier indices.
 * @return Best plane found by RANSAC.
 */
Plane plane_ransac(const std::vector<Vec3> &pts,
                   const int iterations,
                   const double threshold,
                   std::vector<int> &best_inliers);

/**
 * Refine a plane estimate by least-squares fit to known inliers.
 *
 * Uses PCA on the inlier points. The normal is the direction of smallest
 * variance. This is a closed-form (non-iterative) refinement.
 *
 * @param inliers  Points known to lie on the plane.
 * @return Refined plane.
 */
Plane plane_refine(const std::vector<Vec3> &inliers);

} // namespace cartesian
