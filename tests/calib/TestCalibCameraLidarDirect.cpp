#include <cmath>
#include <random>

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

#include "../AssertStatus.hpp"

#include "calib/CalibCameraLidarDirect.hpp"
#include "core/Geometry.hpp"
#include "core/LinearAlgebra.hpp"
#include "core/Transform.hpp"
#include "factors/ParamBlock.hpp"

namespace cartesian {

/** A plane n * p = d of the scene, in the world frame */
struct ScenePlane {
  Vec3 n;
  double d;
  Vec3 min; ///< Bounds of the points of the plane
  Vec3 max;
};

/**
 * A scene of textured planes, in a world frame z ahead and y down, and a
 * camera and a LiDAR looking at it, the camera at the pose `T_WC`
 */
/** The extrinsic T_CL of the scene, the LiDAR x ahead, z up, turned a bit */
static Mat4 true_extrinsic() {
  const Mat3 axes = euler321(deg2rad(Vec3{-90.0, 0.0, -90.0}));
  const Mat3 turn = euler321(deg2rad(Vec3{1.0, -2.0, 1.5}));
  return tf(axes * turn, Vec3{0.05, -0.08, 0.02});
}

struct DirectScene {
  Vec2i res{640, 480};
  VecX intrinsic = (VecX(9) << 500, 500, 320, 240, 0, 0, 0, 0, 0).finished();
  Mat4 T_CL = true_extrinsic();
  std::vector<ScenePlane> planes;

  DirectScene() {
    // A wall 6 m ahead, a floor 1.5 m below, a panel 3 m ahead and a panel
    // 1.8 m ahead
    planes.push_back({Vec3{0, 0, 1}, 6.0, Vec3{-8, -4, 6}, Vec3{8, 1.5, 6}});
    planes.push_back({Vec3{0, 1, 0}, 1.5, Vec3{-8, 1.5, 0}, Vec3{8, 1.5, 6}});
    const Vec3 n = Vec3{0.3, 0.0, 1.0}.normalized();
    const double d = n.dot(Vec3{1, 0, 3});
    planes.push_back({n, d, Vec3{0.2, -1, 2}, Vec3{1.8, 1, 4}});
    const Vec3 lo{-1.2, -0.6, 1.8};
    const Vec3 hi{-0.4, 0.6, 1.8};
    planes.push_back({Vec3{0, 0, 1}, 1.8, lo, hi});
  }

  /** The texture at `p`, in [0, 1] */
  static double texture(const Vec3 &p) {
    const double s = std::sin(2.0 * p.x()) * std::sin(2.5 * p.y() + p.z());
    const bool block = (static_cast<int>(std::floor(p.x() * 2 + 100)) +
                        static_cast<int>(std::floor(p.y() * 2 + 100))) %
                       2;
    return 0.25 + 0.25 * s + (block ? 0.5 : 0.0);
  }

  /** On the plane, within its bounds */
  static bool inside(const ScenePlane &plane, const Vec3 &p) {
    const bool above = (p.array() >= plane.min.array() - 1e-6).all();
    const bool below = (p.array() <= plane.max.array() + 1e-6).all();
    return above && below;
  }

  /** The nearest point `p_W` hit by the ray from `o` along `dir`, if any */
  bool hit(const Vec3 &o, const Vec3 &dir, Vec3 &p_W) const {
    double best = 1e9;
    for (const auto &plane : planes) {
      const double t = (plane.d - plane.n.dot(o)) / plane.n.dot(dir);
      const Vec3 q = o + t * dir;
      if (t > 0 && t < best && inside(plane, q)) {
        best = t;
        p_W = q;
      }
    }
    return best < 1e9;
  }

  /** The image of the camera at `T_WC`, the texture inverted and squared */
  cv::Mat image(const Mat4 &T_WC) const {
    cv::Mat img(res.y(), res.x(), CV_8UC1, cv::Scalar(0));
    const Vec3 o = tf_trans(T_WC);
    const Mat3 C_WC = tf_rot(T_WC);
    for (int v = 0; v < res.y(); v++) {
      for (int u = 0; u < res.x(); u++) {
        const Vec3 dir{(u - 320.0) / 500.0, (v - 240.0) / 500.0, 1.0};
        Vec3 p;
        if (hit(o, C_WC * dir, p)) {
          const double t = texture(p);
          img.at<uint8_t>(v, u) = 255.0 * (1.0 - t) * (1.0 - t);
        }
      }
    }
    return img;
  }

  /** The points of the LiDAR, the camera at `T_WC`, with 1 cm of noise */
  LidarScan scan(const Mat4 &T_WC, const int num_points) const {
    std::mt19937 gen(0);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    std::normal_distribution<double> noise(0.0, 0.01);
    const Mat4 T_LW = tf_inv(T_CL) * tf_inv(T_WC);
    LidarScan scan;
    for (int i = 0; i < num_points; i++) {
      const auto &plane = planes[i % planes.size()];
      const Vec3 size = plane.max - plane.min;
      Vec3 p = plane.min + size.cwiseProduct(Vec3{u(gen), u(gen), u(gen)});
      p -= (plane.n.dot(p) - plane.d) * plane.n; // Onto the plane
      if (inside(plane, p) == false) {
        continue; // Off the plane once on it
      }
      const Vec3 p_noisy = p + noise(gen) * plane.n;
      scan.add(0, tf_point(T_LW, p_noisy), texture(p));
    }
    return scan;
  }
};

TEST(CalibCameraLidarDirect, nid) {
  // Equal values the least, values related less than independent ones, about
  // 1, not 0 for equal ones: each value is shared by two bins
  std::mt19937 gen(0);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  std::vector<double> a, b, c;
  for (int i = 0; i < 10000; i++) {
    a.push_back(u(gen));
    b.push_back(1.0 - a.back() * a.back());
    c.push_back(u(gen));
  }
  ASSERT_LE(nid(a, a), nid(a, b));
  ASSERT_LT(nid(a, b), nid(a, c) - 0.3);
  ASSERT_GT(nid(a, c), 0.9);
}

TEST(CalibCameraLidarDirect, render_lidar) {
  // The points behind the panels are hidden
  DirectScene scene;
  CalibCameraLidarDirect calib;
  ASSERT_OK(calib.add_camera("BrownConrady5", scene.res, scene.intrinsic));
  const LidarScan scan = scene.scan(eye(4), 30000);
  const auto visible = render_lidar(*calib.camera, scene.T_CL, scan.points);
  ASSERT_GT(visible.size(), 1000);
  int hidden = 0;
  for (const int i : visible) {
    const Vec3 p_C = tf_point(scene.T_CL, scan.points[i]);
    Vec3 p;
    ASSERT_TRUE(scene.hit(Vec3::Zero(), p_C.normalized(), p));
    hidden += (std::abs(p.norm() - p_C.norm()) / p.norm() > 0.1) ? 1 : 0;
  }

  // But a few on the edges of the panel, their cells the panel's and the
  // wall's
  ASSERT_LT(hidden, 0.02 * visible.size());
}

TEST(CalibCameraLidarDirect, gradient) {
  // The gradient of the NID against finite differences, 1 cm and 0.5 degrees
  // off, the image blurred as in a solve
  DirectScene scene;
  CalibCameraLidarDirect calib;
  ASSERT_OK(calib.add_camera("BrownConrady5", scene.res, scene.intrinsic));
  calib.add_view(scene.image(eye(4)), scene.scan(eye(4), 50000));
  cv::Mat blurred;
  cv::GaussianBlur(calib.views[0].image, blurred, cv::Size(0, 0), 2.0);
  const std::vector<cv::Mat> images{blurred};

  const Vec3 drpy = deg2rad(Vec3{0.5, -0.3, 0.2});
  const Mat4 dT = tf(euler321(drpy), Vec3{0.01, -0.005, 0.005});
  const Vec7 T = tf_vec(scene.T_CL * dT);
  const auto &points = calib.views[0].points;
  const std::vector<std::vector<int>> visible{
      render_lidar(*calib.camera, tf(T), points)};
  Vec6 grad;
  calib.cost(T, visible, images, &grad);

  const double h = 1e-5;
  Vec6 fd;
  for (int i = 0; i < 6; i++) {
    Vec6 dx = Vec6::Zero();
    dx(i) = h;
    Vec7 T_plus, T_minus;
    const auto type = ParamBlock::EXTRINSIC;
    ParamBlock::plus(type, T.data(), dx.data(), T_plus.data());
    dx(i) = -h;
    ParamBlock::plus(type, T.data(), dx.data(), T_minus.data());
    const double f_plus = calib.cost(T_plus, visible, images);
    const double f_minus = calib.cost(T_minus, visible, images);
    fd(i) = (f_plus - f_minus) / (2.0 * h);
  }
  ASSERT_LT((grad - fd).norm(), 0.05 * fd.norm());
}

TEST(CalibCameraLidarDirect, solve) {
  // Two views, the second 1 m to the side and turned 20 degrees, from a
  // guess 3 cm and 2 degrees off
  DirectScene scene;
  CalibCameraLidarDirect calib;
  ASSERT_OK(calib.add_camera("BrownConrady5", scene.res, scene.intrinsic));
  calib.max_points = 50000; // Fewer points and evaluations, a faster test
  calib.max_rounds = 4;
  calib.max_evals = 300;
  const Mat4 T_WC0 = eye(4);
  const Mat4 T_WC1 = tf(euler321(deg2rad(Vec3{0, 20, 0})), Vec3{-1, 0, 0});
  for (const Mat4 &T_WC : {T_WC0, T_WC1}) {
    calib.add_view(scene.image(T_WC), scene.scan(T_WC, 200000));
  }
  const Vec3 drpy = deg2rad(Vec3{2.0, -1.0, 1.0});
  const Mat4 dT = tf(euler321(drpy), Vec3{0.03, -0.02, 0.02});
  calib.extrinsic = tf_vec(scene.T_CL * dT);
  ASSERT_OK(calib.solve());
  ASSERT_LT(calib.final_nid, calib.initial_nid);

  const Mat4 error = tf_inv(scene.T_CL) * tf(calib.extrinsic);
  const double angle = Eigen::AngleAxisd(tf_rot(error)).angle();
  const double dist = tf_trans(error).norm();
  printf("error: %.4f deg, %.4f m, ", rad2deg(angle), dist);
  printf("nid %.4f -> %.4f\n", calib.initial_nid, calib.final_nid);
  ASSERT_LT(rad2deg(angle), 0.1);
  ASSERT_LT(dist, 0.01);
}

TEST(CalibCameraLidarDirect, search_rotation) {
  // A guess of the translation only, 3 cm off, the rotation searched, the
  // axes of the LiDAR and then a few degrees
  DirectScene scene;
  CalibCameraLidarDirect calib;
  ASSERT_OK(calib.add_camera("BrownConrady5", scene.res, scene.intrinsic));
  calib.max_points = 50000;
  calib.init_search = true;
  const Mat4 T_WC1 = tf(euler321(deg2rad(Vec3{0, 20, 0})), Vec3{-1, 0, 0});
  for (const Mat4 &T_WC : {Mat4{eye(4)}, T_WC1}) {
    calib.add_view(scene.image(T_WC), scene.scan(T_WC, 200000));
  }
  const Vec3 r = tf_trans(scene.T_CL) + Vec3{0.03, -0.02, 0.02};
  calib.extrinsic = tf_vec(tf(eye(3), r));
  ASSERT_OK(calib.solve());

  const Mat4 error = tf_inv(scene.T_CL) * tf(calib.extrinsic);
  const double angle = Eigen::AngleAxisd(tf_rot(error)).angle();
  ASSERT_LT(rad2deg(angle), 0.1);
  ASSERT_LT(tf_trans(error).norm(), 0.01);
}

TEST(CalibCameraLidarDirect, solve_nelder_mead) {
  // As above, with Nelder-Mead instead of L-BFGS
  DirectScene scene;
  CalibCameraLidarDirect calib;
  ASSERT_OK(calib.add_camera("BrownConrady5", scene.res, scene.intrinsic));
  calib.use_gradient = false;
  calib.max_points = 50000;
  calib.max_rounds = 4;
  calib.max_evals = 300;
  const Mat4 T_WC1 = tf(euler321(deg2rad(Vec3{0, 20, 0})), Vec3{-1, 0, 0});
  for (const Mat4 &T_WC : {Mat4{eye(4)}, T_WC1}) {
    calib.add_view(scene.image(T_WC), scene.scan(T_WC, 200000));
  }
  const Vec3 drpy = deg2rad(Vec3{2.0, -1.0, 1.0});
  const Mat4 dT = tf(euler321(drpy), Vec3{0.03, -0.02, 0.02});
  calib.extrinsic = tf_vec(scene.T_CL * dT);
  ASSERT_OK(calib.solve());

  const Mat4 error = tf_inv(scene.T_CL) * tf(calib.extrinsic);
  const double angle = Eigen::AngleAxisd(tf_rot(error)).angle();
  ASSERT_LT(rad2deg(angle), 0.1);
  ASSERT_LT(tf_trans(error).norm(), 0.01);
}

} // namespace cartesian
