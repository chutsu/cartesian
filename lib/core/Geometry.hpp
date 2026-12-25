#pragma once

/**
 * Geometry: angles, points on circles and spheres, 2D lines and circles, and
 * latitudes and longitudes.
 *
 * Contents:
 *
 * - Angles:
 *   - `sinc`: sin(x) / x, also close to 0
 *   - `deg2rad`: Degrees to radians
 *   - `rad2deg`: Radians to degrees
 *   - `wrap180`: Wrap an angle to [-180, 180) deg
 *   - `wrap360`: Wrap an angle to [0, 360) deg
 *   - `wrap_pi`: Wrap an angle to [-pi, pi) rad
 *   - `wrap_2pi`: Wrap an angle to [0, 2 pi) rad
 *
 * - Points:
 *   - `circle`: Point on a circle
 *   - `sphere`: Point on a sphere
 *   - `lookat`: Pose of a camera looking at a target
 *
 * - 2D lines and circles:
 *   - `cross_track_error`: Distance of a point to a line
 *   - `point_left_right`: Side of a line a point is on
 *   - `closest_point`: Closest point on a line to a point
 *   - `fit_circle`: Least squares circle through points
 *   - `intersect_circles`: Intersection points of two circles
 *
 * - Latitude and longitude:
 *   - `EARTH_RADIUS_M`: Radius of the earth [m]
 *   - `latlon_offset`: Latitude and longitude at a north and east offset
 *   - `latlon_diff`: North and east distance between two latlons
 *   - `latlon_dist`: Distance between two latitudes and longitudes
 *
 * Examples:
 *
 *     deg2rad(180.0);                  // pi
 *     wrap180(190.0);                  // -170, angles in [-180, 180)
 *     wrap_pi(1.5 * M_PI);             // -0.5 * pi
 *
 *     // Camera at `pos` looking at `target`, its z-axis forward
 *     const Mat4 T_WC = lookat(pos, target, Vec3{0.0, -1.0, 0.0});
 *
 *     // Lines and circles
 *     Vec2 closest;
 *     closest_point(a, b, p, closest); // Of p on the line through a and b
 *     cross_track_error(a, b, p);      // Distance of p to the line
 *     double cx, cy, r;
 *     fit_circle(points, cx, cy, r);
 *
 *     // North and east offsets [m] of a latitude and longitude [deg]
 *     double lat, lon;
 *     latlon_offset(lat_ref, lon_ref, 100.0, 50.0, &lat, &lon);
 */

#include "DataType.hpp"

namespace cartesian {

/*******************************************************************************
 * ANGLES
 ******************************************************************************/

/**
 * Sinc function.
 */
double sinc(const double x);

/**
 * Degrees to radians
 *
 * @param[in] d Degree to be converted
 * @return Degree in radians
 */
double deg2rad(const double d);

/**
 * Degrees to radians
 *
 * @param[in] d Degree to be converted
 * @return Degree in radians
 */
Vec3 deg2rad(const Vec3 d);

/**
 * Radians to degree
 *
 * @param[in] r Radian to be converted
 * @return Radian in degrees
 */
double rad2deg(const double r);

/**
 * Radians to degree
 *
 * @param[in] r Radian to be converted
 * @return Radian in degrees
 */
Vec3 rad2deg(const Vec3 &r);

/**
 * Wrap angle in degrees to 180
 *
 * @param[in] d Degrees
 * @return Angle wraped to 180
 */
double wrap180(const double d);

/**
 * Wrap angle in degrees to 360
 *
 * @param[in] d Degrees
 * @return Angle wraped to 360
 */
double wrap360(const double d);

/**
 * Wrap angle in radians to PI
 *
 * @param[in] r Radians
 * @return Angle wraped to PI
 */
double wrap_pi(const double r);

/**
 * Wrap angle in radians to 2 PI
 *
 * @param[in] r Radians
 * @return Angle wraped to 2 PI
 */
double wrap_2pi(const double r);

/*******************************************************************************
 * POINTS
 ******************************************************************************/

/**
 * Create a circle point of radius `r` at angle `theta` radians.
 */
Vec2 circle(const double r, const double theta);

/**
 * Create the sphere point with sphere radius `rho` at longitude `theta`
 * [radians] and latitude `phi` [radians].
 */
Vec3 sphere(const double rho, const double theta, const double phi);

/**
 * Create look at matrix.
 */
Mat4 lookat(const Vec3 &cam_pos,
            const Vec3 &target,
            const Vec3 &up_axis = Vec3{0.0, -1.0, 0.0});

/*******************************************************************************
 * 2D LINES AND CIRCLES
 ******************************************************************************/

/**
 * Cross-Track error based on waypoint line between p1, p2, and robot position
 *
 * @param[in] p1 Waypoint 1
 * @param[in] p2 Waypoint 2
 * @param[in] pos Robot position
 * @return Cross track error
 */
double cross_track_error(const Vec2 &p1, const Vec2 &p2, const Vec2 &pos);

/**
 * Check if point `pos` is left or right of line formed by `p1` and `p2`
 *
 * @param[in] p1 Waypoint 1
 * @param[in] p2 Waypoint 2
 * @param[in] pos Robot position
 * @returns
 *    - 1: Point is left of waypoint line formed by `p1` and `p2`
 *    - 2: Point is right of waypoint line formed by `p1` and `p2`
 *    - 0: Point is colinear with waypoint line formed by `p1` and `p2`
 */
int point_left_right(const Vec2 &p1, const Vec2 &p2, const Vec2 &pos);

/**
 * Calculate closest point given waypoint line between `p1`, `p2` and robot
 * position
 *
 * @param[in] p1 Waypoint 1
 * @param[in] p2 Waypoint 2
 * @param[in] p3 Robot position
 * @param[out] closest Closest point
 * @returns
 *    Unit number denoting where the closest point is on waypoint line. For
 *    example, a return value of 0.5 denotes the closest point is half-way
 *    (50%) of the waypoint line, alternatively a negative number denotes the
 *    closest point is behind the first waypoint.
 */
double
closest_point(const Vec2 &p1, const Vec2 &p2, const Vec2 &p3, Vec2 &closest);

/**
 * Fit a circle from a list of points.
 */
void fit_circle(const Vec2s &points, double &cx, double &cy, double &radius);

/**
 * Find the intersect of two circles.
 */
Vec2s intersect_circles(const double cx0,
                        const double cy0,
                        const double r0,
                        const double cx1,
                        const double cy1,
                        const double r1);

/*******************************************************************************
 * LATITUDE AND LONGITUDE
 ******************************************************************************/

#define EARTH_RADIUS_M 6378137.0

/**
 * Calculate new latitude and logitude coordinates with an offset in North and
 * East direction.
 *
 * IMPORTANT NOTE: This function is only an approximation. As such do not rely
 * on this function for precise latitude, longitude offsets.
 *
 * @param lat_ref Latitude of origin (decimal format)
 * @param lon_ref Longitude of origin (decimal format)
 * @param offset_N Offset in North direction (meters)
 * @param offset_E Offset in East direction (meters)
 * @param lat_new New latitude (decimal format)
 * @param lon_new New longitude (decimal format)
 */
void latlon_offset(double lat_ref,
                   double lon_ref,
                   double offset_N,
                   double offset_E,
                   double *lat_new,
                   double *lon_new);

/**
 * Calculate difference in distance in North and East from two GPS coordinates
 *
 * IMPORTANT NOTE: This function is only an approximation. As such do not rely
 * on this function for precise latitude, longitude diffs.
 *
 * @param lat_ref Latitude of origin (decimal format)
 * @param lon_ref Longitude of origin (decimal format)
 * @param lat Latitude of point of interest (decimal format)
 * @param lon Longitude of point of interest (decimal format)
 * @param dist_N Distance of point of interest in North axis [m]
 * @param dist_E Distance of point of interest in East axis [m]
 */
void latlon_diff(double lat_ref,
                 double lon_ref,
                 double lat,
                 double lon,
                 double *dist_N,
                 double *dist_E);

/**
 * Calculate Euclidean distance between two GPS coordintes
 *
 * IMPORTANT NOTE: This function is only an approximation. As such do not rely
 * on this function for precise latitude, longitude distance.
 *
 * @param lat_ref Latitude of origin (decimal format)
 * @param lon_ref Longitude of origin (decimal format)
 * @param lat Latitude of point of interest (decimal format)
 * @param lon Longitude of point of interest (decimal format)
 *
 * @returns Euclidean distance between two GPS coordinates [m]
 */
double latlon_dist(double lat_ref, double lon_ref, double lat, double lon);

} // namespace cartesian
