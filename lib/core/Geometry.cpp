#include "Geometry.hpp"

#include <Eigen/Dense>

namespace cartesian {

/*******************************************************************************
 * ANGLES
 ******************************************************************************/

double sinc(const double x) {
  if (fabs(x) > 1e-6) {
    return sin(x) / x;
  } else {
    static const double c_2 = 1.0 / 6.0;
    static const double c_4 = 1.0 / 120.0;
    static const double c_6 = 1.0 / 5040.0;
    const double x_2 = x * x;
    const double x_4 = x_2 * x_2;
    const double x_6 = x_2 * x_2 * x_2;
    return 1.0 - c_2 * x_2 + c_4 * x_4 - c_6 * x_6;
  }
}

double deg2rad(const double d) { return d * (M_PI / 180.0); }

Vec3 deg2rad(const Vec3 d) { return d * (M_PI / 180.0); }

double rad2deg(const double r) { return r * (180.0 / M_PI); }

Vec3 rad2deg(const Vec3 &r) { return r * (180.0 / M_PI); }

double wrap180(const double euler_angle) {
  return wrap360(euler_angle + 180.0) - 180.0;
}

double wrap360(const double euler_angle) {
  // fmod keeps the sign of the angle
  const double d = fmod(euler_angle, 360.0);
  return (d < 0.0) ? d + 360.0 : d;
}

double wrap_pi(const double r) { return deg2rad(wrap180(rad2deg(r))); }

double wrap_2pi(const double r) { return deg2rad(wrap360(rad2deg(r))); }

/*******************************************************************************
 * POINTS
 ******************************************************************************/

Vec2 circle(const double r, const double theta) {
  return Vec2{r * cos(theta), r * sin(theta)};
}

Vec3 sphere(const double rho, const double theta, const double phi) {
  const double x = rho * sin(theta) * cos(phi);
  const double y = rho * sin(theta) * sin(phi);
  const double z = rho * cos(theta);
  return Vec3{x, y, z};
}

Mat4 lookat(const Vec3 &cam_pos, const Vec3 &target, const Vec3 &up_axis) {
  // Note: If we were using OpenGL the cam_dir would be the opposite direction,
  // since in OpenGL the camera forward is -z. In robotics however our camera
  // is +z forward.
  const Vec3 cam_dir = (target - cam_pos).normalized();
  const Vec3 cam_right = (up_axis.cross(cam_dir)).normalized();
  const Vec3 cam_up = cam_dir.cross(cam_right);

  // clang-format off
  Mat4 A;
  A << cam_right(0), cam_right(1), cam_right(2), 0.0,
       cam_up(0), cam_up(1), cam_up(2), 0.0,
       cam_dir(0), cam_dir(1), cam_dir(2), 0.0,
       0.0, 0.0, 0.0, 1.0;
  // clang-format on

  // clang-format off
  Mat4 B;
  B << 1.0, 0.0, 0.0, -cam_pos(0),
       0.0, 1.0, 0.0, -cam_pos(1),
       0.0, 0.0, 1.0, -cam_pos(2),
       0.0, 0.0, 0.0, 1.0;
  // clang-format on

  Mat4 T_camera_target = A * B;
  Mat4 T_target_camera = T_camera_target.inverse();
  return T_target_camera;
}

/*******************************************************************************
 * 2D LINES AND CIRCLES
 ******************************************************************************/

double cross_track_error(const Vec2 &p1, const Vec2 &p2, const Vec2 &pos) {
  const double x0 = pos(0);
  const double y0 = pos(1);

  const double x1 = p1(0);
  const double y1 = p1(1);

  const double x2 = p2(0);
  const double y2 = p2(1);

  // calculate perpendicular distance between line (p1, p2) and point (pos)
  const double n = ((y2 - y1) * x0 - (x2 - x1) * y0 + x2 * y1 - y2 * x1);
  const double d = sqrt(pow(y2 - y1, 2) + pow(x2 - x1, 2));

  return fabs(n) / d;
}

int point_left_right(const Vec2 &a, const Vec2 &b, const Vec2 &c) {
  const double a0 = a(0);
  const double a1 = a(1);
  const double b0 = b(0);
  const double b1 = b(1);
  const double c0 = c(0);
  const double c1 = c(1);
  const double x = (b0 - a0) * (c1 - a1) - (b1 - a1) * (c0 - a0);

  if (x > 0) {
    return 1; // left
  } else if (x < 0) {
    return 2; // right
  } else if (x == 0) {
    return 0; // parallel
  }

  return -1;
}

double
closest_point(const Vec2 &a, const Vec2 &b, const Vec2 &p, Vec2 &closest) {
  // pre-check
  if ((a - b).norm() == 0) {
    closest = a;
    return -1;
  }

  // calculate closest point
  const Vec2 v1 = p - a;
  const Vec2 v2 = b - a;
  const double t = v1.dot(v2) / v2.squaredNorm();
  closest = a + t * v2;

  return t;
}

void fit_circle(const Vec2s &points, double &cx, double &cy, double &radius) {
  assert(points.size() > 3);

  // Parametric circle equation
  // (x - cx)^2 + (y - cy)^2 = r^2

  // Expand and rewrite the circle equation
  // (x^2 - 2x * cx + cx^2) + (y^2 - 2y * cy + cy^2) = r^2
  // -2x * cx + cx^2 - 2y * cy + cy^2 = r^2 - x^2 - y^2
  // (-2x * cx + cx^2) - (2y * cy + cy^2) - r^2 = -(x^2 + y^2)
  // (-2x * cx) + (-2y * cy) + (-r^2  + cx^2 + cy^2) = -(x^2 + y^2)

  // Matrix form: Ax = b
  // Let
  //   A = [-2x -2y 1]
  //   x = [cx, cy, -r^2 + cx^2 + cy^2]'
  //   b = [-(x^2 + y^2)]'
  // [-2x -2y 1] [cx cy -r^2+cx^2+cy^2]' = [-(x^2 + y^2)]'

  // Form A matrix and vector b
  int nb_points = points.size();
  MatX A;
  VecX b;
  A.resize(nb_points, 3);
  b.resize(nb_points, 1);

  for (int i = 0; i < nb_points; i++) {
    const Vec2 p = points[i];
    A(i, 0) = -2.0 * p.x();
    A(i, 1) = -2.0 * p.y();
    A(i, 2) = 1.0;
    b(i) = -(p.x() * p.x() + p.y() * p.y());
  }

  // Solve Ax = b
  Eigen::JacobiSVD<MatX> svd(A, Eigen::ComputeFullU | Eigen::ComputeFullV);
  VecX x = svd.solve(b);

  // Results
  cx = x(0);
  cy = x(1);
  radius = sqrt((cx * cx) + (cy * cy) - x(2));
}

Vec2s intersect_circles(const double cx0,
                        const double cy0,
                        const double r0,
                        const double cx1,
                        const double cy1,
                        const double r1) {
  Vec2s ipts;

  // Check if circles are separate
  double d = sqrt(pow(cx0 - cx1, 2) + pow(cy0 - cy1, 2));
  if (d > r0 + r1) {
    return ipts;
  }

  // Check if one circle is contained within the other
  if (d < fabs(r0 - r1)) {
    return ipts;
  }

  // Check if circles intersect only at a single point
  double a = (pow(r0, 2) - pow(r1, 2) + pow(d, 2)) / (2.0 * d);
  double h = sqrt(pow(r0, 2) - pow(a, 2));
  double x3 = cx0 + a * (cx1 - cx0) / d;
  double y3 = cy0 + a * (cy1 - cy0) / d;
  if (h < 1e-10) {
    ipts.emplace_back(x3, y3);
    return ipts;
  }

  // Circles interset at two points
  ipts.emplace_back(x3 + h * (cy1 - cy0) / d, y3 - h * (cx1 - cx0) / d);
  ipts.emplace_back(x3 - h * (cy1 - cy0) / d, y3 + h * (cx1 - cx0) / d);
  return ipts;
}

/*******************************************************************************
 * LATITUDE AND LONGITUDE
 ******************************************************************************/

void latlon_offset(double lat_ref,
                   double lon_ref,
                   double offset_N,
                   double offset_E,
                   double *lat_new,
                   double *lon_new) {
  // The inverse of `latlon_diff`, which scales the east distance with the
  // cosine of the new latitude
  *lat_new = lat_ref + rad2deg(offset_N / EARTH_RADIUS_M);
  const double scale = cos(deg2rad(*lat_new));
  *lon_new = lon_ref + rad2deg(offset_E / EARTH_RADIUS_M) / scale;
}

void latlon_diff(double lat_ref,
                 double lon_ref,
                 double lat,
                 double lon,
                 double *dist_N,
                 double *dist_E) {
  double d_lon = lon - lon_ref;
  double d_lat = lat - lat_ref;

  *dist_N = deg2rad(d_lat) * EARTH_RADIUS_M;
  *dist_E = deg2rad(d_lon) * EARTH_RADIUS_M * cos(deg2rad(lat));
}

double latlon_dist(double lat_ref, double lon_ref, double lat, double lon) {
  double dist_N = 0.0;
  double dist_E = 0.0;

  latlon_diff(lat_ref, lon_ref, lat, lon, &dist_N, &dist_E);
  double dist = sqrt(pow(dist_N, 2) + pow(dist_E, 2));

  return dist;
}

} // namespace cartesian
