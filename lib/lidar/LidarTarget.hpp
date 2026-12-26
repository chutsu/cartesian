#pragma once

/**
 * LidarTarget: finding a planar calibration target in a LiDAR scan, fitting
 * its plane, and the initial guess of the camera-LiDAR extrinsic from the
 * planes of the target seen by both.
 *
 * Contents:
 *
 * - Segmentation:
 *   - `lidar_target_points`: Indices of the points of a scan on a target
 *   - `lidar_target_edges`: Indices of the edge points of a board, by side
 *
 * - Planes:
 *   - `lidar_plane`: Plane of points, its normal towards the LiDAR
 *   - `target_plane`: Plane of a target at a pose, its normal towards the
 *     origin
 *
 * - Initialization:
 *   - `lidar_init_extrinsic`: Extrinsic T_C0L from planes seen by both
 *
 * Examples:
 *
 *     // The target is the rectangle [min_xy, max_xy] of the plane z = 0 of
 *     // the target frame, T_LT is a guess of its pose in the LiDAR frame
 *     ASSIGN_OR_RETURN(const auto indices,
 *                      lidar_target_points(scan->points, T_LT, min, max));
 *     std::vector<Vec3> points;
 *     for (const int i : indices) {
 *       points.push_back(scan->points[i]);
 *     }
 *     const Plane plane = lidar_plane(points); // n * p_L + d = 0, d > 0
 *
 *     // The edge points of the board, by side
 *     const auto edges = lidar_target_edges(points, T_LT);
 *     for (const int i : edges[BoardSide::X_MAX]) {
 *       ... // points[i] is on the edge of the largest x
 *     }
 *
 *     // The extrinsic from 3 or more views of the target at different angles
 *     planes_C0.push_back(target_plane(T_C0T)); // From the camera
 *     planes_L.push_back(lidar_plane(points));  // From the LiDAR
 *     ASSIGN_OR_RETURN(const Mat4 T_C0L,
 *                      lidar_init_extrinsic(planes_C0, planes_L));
 *
 *     // With the views where the planes agree, the others are outliers
 *     std::vector<int> ids;
 *     const Vec3 r = Vec3::Zero(); // Guess of r_C0L
 *     const auto T = lidar_init_extrinsic(p_C0, p_L, r, 0.1, 0.05, 200, &ids);
 */

#include <array>
#include <vector>

#include "../core/DataType.hpp"
#include "../core/Plane.hpp"
#include "../core/StatusOr.hpp"

namespace cartesian {

/*******************************************************************************
 * SEGMENTATION
 ******************************************************************************/

/**
 * Indices of the `points` of a scan on a planar target, the rectangle
 * [`min_xy`, `max_xy`] of the plane z = 0 of the target frame, at the pose
 * `T_LT` in the LiDAR frame. `T_LT` is a guess, the points within `margin` [m]
 * of the rectangle are kept, and the plane of the target among them is found
 * with RANSAC, the points within `threshold` [m] of it are on the target. An
 * error if fewer than `min_points` are.
 */
StatusOr<std::vector<int>> lidar_target_points(const std::vector<Vec3> &points,
                                               const Mat4 &T_LT,
                                               const Vec2 &min_xy,
                                               const Vec2 &max_xy,
                                               const double margin = 0.3,
                                               const double threshold = 0.02,
                                               const int min_points = 10);

/** Side of a rectangular board, the edge of the least or largest x or y */
enum BoardSide { X_MIN = 0, X_MAX = 1, Y_MIN = 2, Y_MAX = 3 };

/**
 * Indices of the edge points of a rectangular board, among the `points` on
 * the board, by `BoardSide`. The board is in the plane z = 0 of the target
 * frame, its sides along x and y, at the pose `T_LT` in the LiDAR frame. The
 * points are split along each side in bins of `bin` [m], and the edge point
 * of a bin is its point the farthest out, of the points themselves: `T_LT`
 * only orients the sides, a guess off along the board finds the same points.
 * The bins within `corner` [m] of the ends of a side are skipped, their
 * points are near two sides.
 */
std::array<std::vector<int>, 4>
lidar_target_edges(const std::vector<Vec3> &points,
                   const Mat4 &T_LT,
                   const double bin = 0.02,
                   const double corner = 0.05);

/*******************************************************************************
 * PLANES
 ******************************************************************************/

/**
 * Least squares plane of `points`, n * p + d = 0, with the normal towards the
 * origin of their frame, the LiDAR, so that d > 0
 */
Plane lidar_plane(const std::vector<Vec3> &points);

/**
 * Plane of a target, the plane z = 0 of the target frame, at the pose `T_FT`
 * in a frame F, with the normal towards the origin of F
 */
Plane target_plane(const Mat4 &T_FT);

/*******************************************************************************
 * INITIALIZATION
 ******************************************************************************/

/**
 * Extrinsic T_C0L from the planes of a target in camera 0, `planes_C0`, and in
 * the LiDAR, `planes_L`, of the same views, with the normals towards the
 * sensors. The rotation aligns the normals, n_C0 = C_C0L * n_L, and the
 * translation solves n_C0 * r_C0L = d_L - d_C0 by least squares. The normals
 * of views of the target turned about one axis only do not constrain the
 * translation along it, it is the one of the guess `r_guess` there.
 *
 * RANSAC over the views: the extrinsic of 3 random views, of `iterations`,
 * with the most views that agree with it, their normals within
 * `angle_threshold` [rad] and their distances within `dist_threshold` [m],
 * solved again from all of them. The views that agree are the `inliers`, if
 * not null. An error if no views have normals that span 2 dimensions, e.g.
 * of views of the target at the same angle.
 */
StatusOr<Mat4> lidar_init_extrinsic(const std::vector<Plane> &planes_C0,
                                    const std::vector<Plane> &planes_L,
                                    const Vec3 &r_guess = Vec3::Zero(),
                                    const double angle_threshold = 0.1,
                                    const double dist_threshold = 0.05,
                                    const int iterations = 200,
                                    std::vector<int> *inliers = nullptr);

} // namespace cartesian
