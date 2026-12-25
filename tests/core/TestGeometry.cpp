#include <cmath>

#include <gtest/gtest.h>

#include "core/Geometry.hpp"
#include "core/Transform.hpp"

namespace cartesian {

TEST(Geometry, sinc) {
  ASSERT_NEAR(sinc(0.0), 1.0, 1e-12);
  ASSERT_NEAR(sinc(1e-8), 1.0, 1e-12);
  ASSERT_NEAR(sinc(M_PI / 2.0), 2.0 / M_PI, 1e-12);
  ASSERT_NEAR(sinc(M_PI), 0.0, 1e-12);
}

TEST(Geometry, deg2rad_rad2deg) {
  ASSERT_NEAR(deg2rad(180.0), M_PI, 1e-12);
  ASSERT_NEAR(rad2deg(M_PI / 2.0), 90.0, 1e-12);
  const Vec3 d{10.0, -45.0, 90.0};
  ASSERT_NEAR((rad2deg(deg2rad(d)) - d).norm(), 0.0, 1e-12);
}

TEST(Geometry, wrap180) {
  ASSERT_NEAR(wrap180(0.0), 0.0, 1e-12);
  ASSERT_NEAR(wrap180(90.0), 90.0, 1e-12);
  ASSERT_NEAR(wrap180(190.0), -170.0, 1e-12);
  ASSERT_NEAR(wrap180(-170.0), -170.0, 1e-12);
  ASSERT_NEAR(wrap180(540.0), -180.0, 1e-12);
}

TEST(Geometry, wrap180_below_minus_180) {
  ASSERT_NEAR(wrap180(-190.0), 170.0, 1e-12);
  ASSERT_NEAR(wrap_pi(deg2rad(-190.0)), deg2rad(170.0), 1e-12);
}

TEST(Geometry, wrap360) {
  ASSERT_NEAR(wrap360(10.0), 10.0, 1e-12);
  ASSERT_NEAR(wrap360(370.0), 10.0, 1e-12);
  ASSERT_NEAR(wrap360(-10.0), 350.0, 1e-12);
}

TEST(Geometry, wrap360_below_minus_360) {
  ASSERT_NEAR(wrap360(-370.0), 350.0, 1e-12);
}

TEST(Geometry, wrap_pi_and_2pi) {
  ASSERT_NEAR(wrap_pi(1.5 * M_PI), -0.5 * M_PI, 1e-12);
  ASSERT_NEAR(wrap_2pi(2.5 * M_PI), 0.5 * M_PI, 1e-12);
}

TEST(Geometry, circle_and_sphere) {
  const Vec2 p = circle(2.0, M_PI / 2.0);
  ASSERT_NEAR((p - Vec2{0.0, 2.0}).norm(), 0.0, 1e-12);

  // theta is the angle from the z-axis, phi the angle in the x-y plane
  ASSERT_NEAR((sphere(3.0, 0.0, 0.0) - Vec3{0.0, 0.0, 3.0}).norm(), 0, 1e-12);
  const Vec3 q = sphere(3.0, M_PI / 2.0, M_PI / 2.0);
  ASSERT_NEAR((q - Vec3{0.0, 3.0, 0.0}).norm(), 0.0, 1e-12);
}

TEST(Geometry, lookat) {
  // The camera is at `cam_pos` and its z-axis points to the target
  const Vec3 cam_pos{1.0, 2.0, 3.0};
  const Vec3 target{1.0, 2.0, 10.0};
  const Mat4 T_TC = lookat(cam_pos, target, Vec3{0.0, -1.0, 0.0});
  ASSERT_NEAR((tf_trans(T_TC) - cam_pos).norm(), 0.0, 1e-12);
  const Vec3 z = tf_rot(T_TC).col(2);
  ASSERT_NEAR((z - Vec3{0.0, 0.0, 1.0}).norm(), 0.0, 1e-12);
  ASSERT_NEAR(tf_rot(T_TC).determinant(), 1.0, 1e-12);
}

TEST(Geometry, cross_track_error) {
  const Vec2 p1{0.0, 0.0};
  const Vec2 p2{10.0, 0.0};
  ASSERT_NEAR(cross_track_error(p1, p2, Vec2{5.0, 2.0}), 2.0, 1e-12);
}

TEST(Geometry, point_left_right) {
  const Vec2 a{0.0, 0.0};
  const Vec2 b{1.0, 0.0};
  ASSERT_EQ(point_left_right(a, b, Vec2{0.5, 1.0}), 1);  // Left
  ASSERT_EQ(point_left_right(a, b, Vec2{0.5, -1.0}), 2); // Right
  ASSERT_EQ(point_left_right(a, b, Vec2{2.0, 0.0}), 0);  // On the line
}

TEST(Geometry, closest_point) {
  Vec2 closest;
  const Vec2 a{0.0, 0.0};
  const Vec2 b{4.0, 0.0};
  const double t = closest_point(a, b, Vec2{1.0, 3.0}, closest);
  ASSERT_NEAR(t, 0.25, 1e-12);
  ASSERT_NEAR((closest - Vec2{1.0, 0.0}).norm(), 0.0, 1e-12);

  // A degenerate line is its first point
  ASSERT_EQ(closest_point(a, a, Vec2{1.0, 3.0}, closest), -1);
  ASSERT_NEAR(closest.norm(), 0.0, 1e-12);
}

TEST(Geometry, fit_circle) {
  Vec2s points;
  for (int i = 0; i < 10; i++) {
    const double theta = 2.0 * M_PI * i / 10.0;
    points.push_back(Vec2{1.0, -2.0} + circle(3.0, theta));
  }

  double cx = 0.0;
  double cy = 0.0;
  double radius = 0.0;
  fit_circle(points, cx, cy, radius);
  ASSERT_NEAR(cx, 1.0, 1e-9);
  ASSERT_NEAR(cy, -2.0, 1e-9);
  ASSERT_NEAR(radius, 3.0, 1e-9);
}

TEST(Geometry, intersect_circles) {
  // Two points
  const auto two = intersect_circles(0.0, 0.0, 5.0, 8.0, 0.0, 5.0);
  ASSERT_EQ(two.size(), 2);
  for (const auto &p : two) {
    ASSERT_NEAR(p.norm(), 5.0, 1e-9);
    ASSERT_NEAR((p - Vec2{8.0, 0.0}).norm(), 5.0, 1e-9);
  }

  // One point, the circles touch
  const auto one = intersect_circles(0.0, 0.0, 1.0, 2.0, 0.0, 1.0);
  ASSERT_EQ(one.size(), 1);
  ASSERT_NEAR((one[0] - Vec2{1.0, 0.0}).norm(), 0.0, 1e-9);

  // None, separate or one inside the other
  ASSERT_TRUE(intersect_circles(0.0, 0.0, 1.0, 5.0, 0.0, 1.0).empty());
  ASSERT_TRUE(intersect_circles(0.0, 0.0, 5.0, 0.5, 0.0, 1.0).empty());
}

TEST(Geometry, latlon_diff_and_dist) {
  // 0.001 deg of latitude north of the reference
  double dist_N = 0.0;
  double dist_E = 0.0;
  latlon_diff(51.0, 0.0, 51.001, 0.0, &dist_N, &dist_E);
  ASSERT_NEAR(dist_N, deg2rad(0.001) * EARTH_RADIUS_M, 1e-6);
  ASSERT_NEAR(dist_E, 0.0, 1e-9);
  ASSERT_NEAR(latlon_dist(51.0, 0.0, 51.001, 0.0), dist_N, 1e-9);
}

TEST(Geometry, latlon_offset) {
  double lat = 0.0;
  double lon = 0.0;
  latlon_offset(51.0, 0.0, 100.0, 50.0, &lat, &lon);

  double dist_N = 0.0;
  double dist_E = 0.0;
  latlon_diff(51.0, 0.0, lat, lon, &dist_N, &dist_E);
  ASSERT_NEAR(dist_N, 100.0, 1e-3);
  ASSERT_NEAR(dist_E, 50.0, 1e-3);
}

} // namespace cartesian
