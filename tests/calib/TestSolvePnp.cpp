#include <cmath>

#include <gtest/gtest.h>

#include "calib/SolvePnp.hpp"
#include "core/Geometry.hpp"
#include "core/Transform.hpp"
#include "sim/SimCamera.hpp"

namespace cartesian {

/** The corners of a planar grid of 6 x 8 points, 5 cm apart, z = 0 */
static Vec3s grid_points() {
  Vec3s points;
  for (int r = 0; r < 6; r++) {
    for (int c = 0; c < 8; c++) {
      points.emplace_back(0.05 * c, 0.05 * r, 0.0);
    }
  }
  return points;
}

/** The keypoints of the `points` of a target at `T_CT`, all of them */
static Vec2s project(const CameraGeometry &camera,
                     const Mat4 &T_CT,
                     const Vec3s &points) {
  Vec2s keypoints;
  for (const Vec3 &p : points) {
    Vec2 z;
    camera.project(tf_point(T_CT, p), z);
    keypoints.push_back(z);
  }
  return keypoints;
}

/** The angle [deg] and the distance [m] between two poses */
static Vec2 pose_error(const Mat4 &T_a, const Mat4 &T_b) {
  const Mat4 dT = tf_inv(T_a) * T_b;
  const double angle = Eigen::AngleAxisd(tf_rot(dT)).angle();
  return Vec2{rad2deg(angle), tf_trans(dT).norm()};
}

using Method = SolvePnp::Method;

TEST(SolvePnp, exact) {
  // A distorted pinhole camera, noise-free keypoints: all methods exact
  SimCamera sim;
  sim.fov = 90.0;
  const Vec4 dist{-0.2, 0.05, 0.0, 0.0};
  const CameraGeometry camera = sim.make_brown_conrady4(dist);
  const Vec3s points = grid_points();
  const Vec3 rpy = deg2rad(Vec3{10.0, -20.0, 5.0});
  const Mat4 T_CT = tf(euler321(rpy), Vec3{-0.15, -0.1, 0.6});
  const Vec2s keypoints = project(camera, T_CT, points);

  for (const auto method : {Method::OPENCV, Method::CERES, Method::EIGEN}) {
    SolvePnp pnp{camera};
    pnp.method = method;
    Mat4 T_est;
    ASSERT_EQ(pnp.estimate(keypoints, points, T_est), 0);
    const Vec2 err = pose_error(T_CT, T_est);
    ASSERT_LT(err(0), 1e-4); // [deg]
    ASSERT_LT(err(1), 1e-5); // [m]
  }
}

TEST(SolvePnp, fisheye) {
  // A 180 degree fisheye, the target partly more than 85 degrees off the
  // axis, all of its keypoints used by Ceres and Eigen
  SimCamera sim;
  sim.fov = 180.0;
  const CameraGeometry camera = sim.make_kannala_brandt4();
  const Vec3s points = grid_points();
  const Vec3 rpy = deg2rad(Vec3{0.0, 60.0, 0.0});
  const Mat4 T_CT = tf(euler321(rpy), Vec3{0.3, -0.1, 0.1});
  const Vec2s keypoints = project(camera, T_CT, points);
  int far = 0;
  for (const Vec3 &p : points) {
    const Vec3 p_C = tf_point(T_CT, p);
    far += (rad2deg(std::acos(p_C.normalized().z())) > 85.0) ? 1 : 0;
  }
  ASSERT_GT(far, 0);

  for (const auto method : {Method::CERES, Method::EIGEN}) {
    SolvePnp pnp{camera};
    pnp.method = method;
    Mat4 T_est;
    ASSERT_EQ(pnp.estimate(keypoints, points, T_est), 0);
    const Vec2 err = pose_error(T_CT, T_est);
    ASSERT_LT(err(0), 1e-4);
    ASSERT_LT(err(1), 1e-5);
  }
}

TEST(SolvePnp, not_planar) {
  // Points off the plane z = 0, not a planar target for Ceres and Eigen
  SimCamera sim;
  const CameraGeometry camera = sim.make_brown_conrady4();
  Vec3s points = grid_points();
  points[3].z() = 0.1;
  const Mat4 T_CT = tf(Mat3::Identity(), Vec3{-0.2, -0.1, 0.8});
  const Vec2s keypoints = project(camera, T_CT, points);
  for (const auto method : {Method::CERES, Method::EIGEN}) {
    SolvePnp pnp{camera};
    pnp.method = method;
    Mat4 T_est;
    ASSERT_EQ(pnp.estimate(keypoints, points, T_est), -1);
  }
}

} // namespace cartesian
