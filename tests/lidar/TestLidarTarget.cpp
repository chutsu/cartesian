#include <array>
#include <random>

#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "core/Geometry.hpp"
#include "core/LinearAlgebra.hpp"
#include "core/Transform.hpp"
#include "lidar/LidarTarget.hpp"

namespace cartesian {

/** Camera-LiDAR extrinsic and the poses of a 1m x 1m target in 4 views */
struct LidarTargetSetup {
  const Vec3 rpy{0.05, -0.1, 0.2};
  const Mat4 T_C0L = tf(euler321(rpy), Vec3{0.1, -0.05, 0.02});
  const Vec2 min_xy{0.0, 0.0};
  const Vec2 max_xy{1.0, 1.0};
  std::vector<Mat4> poses_C0T;

  LidarTargetSetup() {
    const Vec3 r{-0.5, -0.5, 2.0};
    poses_C0T.push_back(tf(euler321(Vec3{0.0, 0.0, 0.0}), r));
    poses_C0T.push_back(tf(euler321(Vec3{0.5, 0.0, 0.1}), r));
    poses_C0T.push_back(tf(euler321(Vec3{0.0, 0.5, -0.1}), r));
    poses_C0T.push_back(tf(euler321(Vec3{-0.4, -0.4, 0.2}), r));
  }

  /** Points of the target in the LiDAR frame, with noise, and clutter */
  std::vector<Vec3> scan(const Mat4 &T_C0T, std::mt19937 &gen) const {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    std::normal_distribution<double> noise(0.0, 0.005);
    const Mat4 T_LT = tf_inv(T_C0L) * T_C0T;

    std::vector<Vec3> points;
    for (int i = 0; i < 500; i++) {
      const Vec3 p_T{u(gen), u(gen), noise(gen)};
      points.push_back(tf_point(T_LT, p_T));
    }
    for (int i = 0; i < 500; i++) {
      const Vec3 p_T{6.0 * u(gen) - 3.0, 6.0 * u(gen) - 3.0, 4.0 * u(gen)};
      points.push_back(tf_point(T_LT, p_T));
    }
    return points;
  }
};

TEST(LidarTarget, target_points) {
  LidarTargetSetup setup;
  std::mt19937 gen(1);
  const Mat4 T_LT = tf_inv(setup.T_C0L) * setup.poses_C0T[1];
  const std::vector<Vec3> points = setup.scan(setup.poses_C0T[1], gen);

  // A guess 5 cm off, the points of the target are the first 500
  const Mat4 T_LT_guess = T_LT * tf(eye(3), Vec3{0.05, 0.0, 0.05});
  const auto &min = setup.min_xy;
  const auto &max = setup.max_xy;
  const auto indices = lidar_target_points(points, T_LT_guess, min, max);
  ASSERT_OK(indices);
  int on_target = 0;
  for (const int i : *indices) {
    on_target += (i < 500) ? 1 : 0;
  }
  ASSERT_GT(on_target, 490);
  ASSERT_LT(indices->size() - on_target, 10);

  // The plane of the target points, its normal towards the LiDAR
  std::vector<Vec3> target;
  for (const int i : *indices) {
    target.push_back(points[i]);
  }
  const Plane plane = lidar_plane(target);
  const Plane expected = target_plane(T_LT);
  ASSERT_GT(plane.d, 0.0);
  ASSERT_GT(plane.normal.dot(expected.normal), 0.999);
  ASSERT_NEAR(plane.d, expected.d, 0.01);

  // A guess far from the target
  const Mat4 T_far = T_LT * tf(eye(3), Vec3{20.0, 0.0, 0.0});
  const auto far = lidar_target_points(points, T_far, min, max);
  ASSERT_EQ(far.status.code, Status::NOT_FOUND);
}

TEST(LidarTarget, target_edges) {
  // A grid of points every 5 mm on the board [0, 1] x [0, 0.8], 1 m away
  const Mat4 T_LT = tf(euler321(Vec3{0.1, 0.2, 0.0}), Vec3{-0.5, -0.4, 1.0});
  std::vector<Vec3> points;
  for (double x = 0.0025; x < 1.0; x += 0.005) {
    for (double y = 0.0025; y < 0.8; y += 0.005) {
      points.push_back(tf_point(T_LT, Vec3{x, y, 0.0}));
    }
  }

  // An edge point per 2 cm bin, without the 5 cm of the corners, on its
  // edge, also from a guess of the pose 10 cm off along the board
  const Mat4 T_LT_guess = T_LT * tf(eye(3), Vec3{0.1, -0.1, 0.0});
  const auto edges = lidar_target_edges(points, T_LT_guess);
  const Mat4 T_TL = tf_inv(T_LT);
  const std::array<int, 4> axis{0, 0, 1, 1};
  const Vec4 edge{0.0, 1.0, 0.0, 0.8};
  const std::array<int, 4> num_bins{35, 35, 45, 45};
  for (int side = 0; side < 4; side++) {
    ASSERT_NEAR(edges[side].size(), num_bins[side], 1);
    for (const int i : edges[side]) {
      const Vec3 p_T = tf_point(T_TL, points[i]);
      ASSERT_NEAR(p_T[axis[side]], edge[side], 0.003);
    }
  }
}

TEST(LidarTarget, target_plane) {
  // A target 2m in front, facing away from the origin
  const Mat4 T_FT = tf(euler321(Vec3{M_PI, 0.0, 0.0}), Vec3{0.0, 0.0, 2.0});
  const Plane plane = target_plane(T_FT);
  ASSERT_NEAR((plane.normal - Vec3{0.0, 0.0, -1.0}).norm(), 0.0, 1e-9);
  ASSERT_NEAR(plane.d, 2.0, 1e-9);
  ASSERT_NEAR(plane.dist(tf_point(T_FT, Vec3{0.3, 0.4, 0.0})), 0.0, 1e-9);
}

TEST(LidarTarget, init_extrinsic) {
  LidarTargetSetup setup;
  std::mt19937 gen(2);
  std::vector<Plane> planes_C0;
  std::vector<Plane> planes_L;
  for (const Mat4 &T_C0T : setup.poses_C0T) {
    const Mat4 T_LT = tf_inv(setup.T_C0L) * T_C0T;
    const auto &min = setup.min_xy;
    const auto &max = setup.max_xy;
    const std::vector<Vec3> points = setup.scan(T_C0T, gen);
    const auto indices = lidar_target_points(points, T_LT, min, max);
    ASSERT_OK(indices);

    std::vector<Vec3> target;
    for (const int i : *indices) {
      target.push_back(points[i]);
    }
    planes_C0.push_back(target_plane(T_C0T));
    planes_L.push_back(lidar_plane(target));
  }

  // The extrinsic within a degree and a few centimeters
  const auto T_C0L = lidar_init_extrinsic(planes_C0, planes_L);
  ASSERT_OK(T_C0L);
  const Mat4 dT = tf_inv(setup.T_C0L) * *T_C0L;
  const double angle = Eigen::AngleAxisd(tf_rot(dT)).angle();
  ASSERT_LT(angle, deg2rad(1.0));
  ASSERT_LT(tf_trans(dT).norm(), 0.03);
}

TEST(LidarTarget, init_extrinsic_outliers) {
  LidarTargetSetup setup;
  const Mat4 T_LC0 = tf_inv(setup.T_C0L);
  std::vector<Plane> planes_C0;
  std::vector<Plane> planes_L;
  for (const Mat4 &T_C0T : setup.poses_C0T) {
    planes_C0.push_back(target_plane(T_C0T));
    planes_L.push_back(target_plane(T_LC0 * T_C0T));
  }

  // 2 views where the LiDAR found a wall instead of the target
  const Mat4 T_C0T = tf(euler321(Vec3{0.3, 0.3, 0.0}), Vec3{0.0, 0.0, 2.0});
  const Mat4 T_LW0 = tf(euler321(Vec3{0.0, M_PI / 2.0, 0.0}), Vec3{3, 0, 0});
  const Mat4 T_LW1 = tf(euler321(Vec3{M_PI / 2.0, 0.0, 0.0}), Vec3{0, 4, 0});
  planes_C0.push_back(target_plane(T_C0T));
  planes_L.push_back(target_plane(T_LW0));
  planes_C0.push_back(target_plane(T_C0T));
  planes_L.push_back(target_plane(T_LW1));

  // The extrinsic of the 4 views of the target, the walls are outliers
  std::vector<int> ids; // The inliers
  const auto &p_C0 = planes_C0;
  const auto &p_L = planes_L;
  const Vec3 r = Vec3::Zero();
  const auto T_C0L = lidar_init_extrinsic(p_C0, p_L, r, 0.1, 0.05, 200, &ids);
  ASSERT_OK(T_C0L);
  ASSERT_LT((*T_C0L - setup.T_C0L).norm(), 1e-6);
  ASSERT_EQ(ids, (std::vector<int>{0, 1, 2, 3}));
}

TEST(LidarTarget, init_extrinsic_one_axis) {
  // Views of the target turned about the y axis of the camera only, the
  // normals do not constrain the translation along y
  LidarTargetSetup setup;
  const Mat4 T_LC0 = tf_inv(setup.T_C0L);
  std::vector<Plane> planes_C0;
  std::vector<Plane> planes_L;
  for (const double yaw : {-0.5, -0.2, 0.0, 0.3, 0.6}) {
    const Mat4 T_C0T = tf(euler321(Vec3{0.0, yaw, 0.0}), Vec3{0, 0, 2});
    planes_C0.push_back(target_plane(T_C0T));
    planes_L.push_back(target_plane(T_LC0 * T_C0T));
  }

  // The rotation, the translation along x and z, and the guess along y
  const Vec3 r_true = tf_trans(setup.T_C0L);
  const Vec3 r_guess{0.0, 0.3, 0.0};
  const auto T_C0L = lidar_init_extrinsic(planes_C0, planes_L, r_guess);
  ASSERT_OK(T_C0L);
  const Mat3 dC = tf_rot(setup.T_C0L).transpose() * tf_rot(*T_C0L);
  ASSERT_LT(Eigen::AngleAxisd(dC).angle(), 1e-6);
  const Vec3 r = tf_trans(*T_C0L);
  ASSERT_NEAR(r.x(), r_true.x(), 1e-6);
  ASSERT_NEAR(r.y(), r_guess.y(), 1e-6);
  ASSERT_NEAR(r.z(), r_true.z(), 1e-6);
}

TEST(LidarTarget, init_extrinsic_errors) {
  LidarTargetSetup setup;
  std::vector<Plane> planes_C0;
  std::vector<Plane> planes_L;
  const Mat4 T_LC0 = tf_inv(setup.T_C0L);

  // The target at the same angle, moved, does not give the translation
  for (const double x : {-0.5, 0.0, 0.5}) {
    const Mat4 T_C0T = tf(eye(3), Vec3{x, 0.0, 2.0});
    planes_C0.push_back(target_plane(T_C0T));
    planes_L.push_back(target_plane(T_LC0 * T_C0T));
  }
  const auto same = lidar_init_extrinsic(planes_C0, planes_L);
  ASSERT_EQ(same.status.code, Status::FAILED_PRECONDITION);

  // Not as many planes
  planes_L.pop_back();
  const auto bad = lidar_init_extrinsic(planes_C0, planes_L);
  ASSERT_EQ(bad.status.code, Status::INVALID_ARGUMENT);
}

} // namespace cartesian
