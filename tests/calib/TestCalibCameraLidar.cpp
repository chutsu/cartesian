#include <cmath>
#include <random>

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

#include "../AssertStatus.hpp"

#include "calib/CalibCameraLidar.hpp"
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

TEST(CalibCameraLidar, render_lidar) {
  // The points behind the panels are hidden
  DirectScene scene;
  CalibCameraLidar calib;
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

TEST(CalibCameraLidar, render_lidar_image) {
  // Half the resolution, without filling the holes: the point of a pixel
  // projects into it, is the nearest there, and gives the pixel its intensity
  DirectScene scene;
  CalibCameraLidar calib;
  ASSERT_OK(calib.add_camera("BrownConrady5", scene.res, scene.intrinsic));
  const auto &camera = *calib.camera;
  const LidarScan scan = scene.scan(eye(4), 50000);
  const auto &pts = scan.points;
  const auto &I = scan.intensities;
  const Mat4 &T = scene.T_CL;
  cv::Mat image;
  cv::Mat index;
  render_lidar_image(camera, T, pts, I, 0.5, 0, image, index);
  ASSERT_EQ(image.cols, 320);
  ASSERT_EQ(image.rows, 240);
  ASSERT_EQ(image.type(), CV_8U);
  ASSERT_EQ(index.type(), CV_32S);
  int num_pixels = 0;
  int hidden = 0;
  for (int v = 0; v < index.rows; v++) {
    for (int u = 0; u < index.cols; u++) {
      const int i = index.at<int>(v, u);
      if (i < 0) {
        continue;
      }
      num_pixels++;
      const Vec3 p_C = tf_point(T, pts[i]);
      Vec2 z;
      ASSERT_EQ(camera.project(p_C, z), 0);
      ASSERT_EQ(static_cast<int>(z.x() * 0.5), u);
      ASSERT_EQ(static_cast<int>(z.y() * 0.5), v);
      ASSERT_EQ(image.at<uchar>(v, u), cv::saturate_cast<uchar>(255 * I[i]));
      Vec3 p;
      ASSERT_TRUE(scene.hit(Vec3::Zero(), p_C.normalized(), p));
      hidden += (std::abs(p.norm() - p_C.norm()) / p.norm() > 0.1) ? 1 : 0;
    }
  }
  ASSERT_GT(num_pixels, 10000);
  ASSERT_LT(hidden, 0.02 * num_pixels); // But a few on the edges

  // The holes filled 3 pixels: more pixels, their points within 3 pixels
  cv::Mat filled;
  cv::Mat index3;
  render_lidar_image(camera, T, pts, I, 0.5, 3, filled, index3);
  int num_filled = 0;
  for (int v = 0; v < index3.rows; v++) {
    for (int u = 0; u < index3.cols; u++) {
      const int i = index3.at<int>(v, u);
      if (i < 0) {
        continue;
      }
      num_filled++;
      Vec2 z;
      ASSERT_EQ(camera.project(tf_point(T, pts[i]), z), 0);
      ASSERT_LE(std::abs(static_cast<int>(z.x() * 0.5) - u), 3);
      ASSERT_LE(std::abs(static_cast<int>(z.y() * 0.5) - v), 3);
    }
  }
  ASSERT_GT(num_filled, num_pixels);
}

TEST(CalibCameraLidar, shade_lidar_image) {
  // The wall 6 m ahead faces the camera, bright near the center, the floor
  // 1.5 m below is seen at a grazing angle, darker
  DirectScene scene;
  CalibCameraLidar calib;
  ASSERT_OK(calib.add_camera("BrownConrady5", scene.res, scene.intrinsic));
  const LidarScan scan = scene.scan(eye(4), 200000);
  const auto &pts = scan.points;
  const Mat4 &T = scene.T_CL;
  cv::Mat image;
  cv::Mat index;
  const auto &I = scan.intensities;
  render_lidar_image(*calib.camera, T, pts, I, 0.5, 2, image, index);
  const cv::Mat shaded = shade_lidar_image(T, pts, index);
  ASSERT_EQ(shaded.type(), CV_8U);
  ASSERT_EQ(shaded.size(), index.size());

  // The mean shade of the pixels of the wall and of the floor
  double wall = 0.0;
  double floor = 0.0;
  int n_wall = 0;
  int n_floor = 0;
  for (int v = 0; v < index.rows; v++) {
    for (int u = 0; u < index.cols; u++) {
      const int i = index.at<int>(v, u);
      if (i < 0 || shaded.at<uchar>(v, u) == 0) {
        continue;
      }
      const Vec3 p_C = tf_point(T, pts[i]);
      if (std::abs(p_C.z() - 6.0) < 0.05 && std::abs(p_C.x()) < 1.0) {
        wall += shaded.at<uchar>(v, u);
        n_wall++;
      } else if (std::abs(p_C.y() - 1.5) < 0.05) {
        floor += shaded.at<uchar>(v, u);
        n_floor++;
      }
    }
  }
  ASSERT_GT(n_wall, 100);
  ASSERT_GT(n_floor, 100);
  ASSERT_GT(wall / n_wall, 200.0);
  ASSERT_LT(floor / n_floor, wall / n_wall - 50.0);
}

TEST(CalibCameraLidar, extrinsic_from_matches) {
  // The points matched to their pixels with 1 px of noise, a third of them
  // to random pixels
  DirectScene scene;
  CalibCameraLidar calib;
  ASSERT_OK(calib.add_camera("BrownConrady5", scene.res, scene.intrinsic));
  const auto &camera = *calib.camera;
  std::mt19937 gen(0);
  std::normal_distribution<double> noise(0.0, 1.0);
  std::uniform_real_distribution<double> u(0.0, 640.0);
  std::uniform_real_distribution<double> v(0.0, 480.0);
  std::vector<Vec3> p_L;
  std::vector<Vec2> z;
  for (const Vec3 &p : scene.scan(eye(4), 3000).points) {
    Vec2 z_p;
    if (camera.project(tf_point(scene.T_CL, p), z_p) != 0) {
      continue;
    }
    const bool wrong = (p_L.size() % 3 == 0);
    p_L.push_back(p);
    z.push_back(wrong ? Vec2{u(gen), v(gen)} : z_p + Vec2{noise(gen), 0.0});
    z.back().y() += wrong ? 0.0 : noise(gen);
  }

  // The extrinsic within 1 cm and 0.1 degrees, the right matches the inliers
  std::vector<int> inliers;
  const auto T = extrinsic_from_matches(camera, p_L, z, 3.0, 30, &inliers);
  ASSERT_OK(T);
  const Mat4 dT = tf_inv(scene.T_CL) * *T;
  ASSERT_LT(tf_trans(dT).norm(), 0.01);
  ASSERT_LT(rad2deg(Eigen::AngleAxisd(tf_rot(dT)).angle()), 0.1);
  ASSERT_GT(inliers.size(), 0.6 * p_L.size());
  ASSERT_LT(inliers.size(), 0.7 * p_L.size());

  // Too few matches
  const std::vector<Vec3> few_p(p_L.begin(), p_L.begin() + 10);
  const std::vector<Vec2> few_z(z.begin(), z.begin() + 10);
  const auto few = extrinsic_from_matches(camera, few_p, few_z, 3.0, 30);
  ASSERT_EQ(few.status.code, Status::NOT_FOUND);
}

TEST(CalibCameraLidar, match_features_errors) {
  // Without the models, also of the default, features + edges, and with
  // models that do not load
  DirectScene scene;
  CalibCameraLidar calib;
  ASSERT_OK(calib.add_camera("BrownConrady5", scene.res, scene.intrinsic));
  calib.add_view(scene.image(eye(4)), scene.scan(eye(4), 5000));
  ASSERT_EQ(calib.method(), "features + edges");
  ASSERT_EQ(calib.match_features().code, Status::FAILED_PRECONDITION);
  ASSERT_EQ(calib.solve().code, Status::FAILED_PRECONDITION);
  calib.aliked_model = "/no/such/aliked.onnx";
  calib.lightglue_model = "/no/such/lightglue.onnx";
  ASSERT_EQ(calib.match_features().code, Status::IO_ERROR);
  ASSERT_EQ(calib.solve().code, Status::IO_ERROR);
}

TEST(CalibCameraLidar, edge_distance_image) {
  // A vertical step at u = 100: the distance grows a pixel a pixel away from
  // it, at most the max distance
  cv::Mat image(100, 200, CV_32F, cv::Scalar(0.2));
  image(cv::Rect(100, 0, 100, 100)).setTo(0.8);
  const cv::Mat dist = edge_distance_image(image, 0.0, 30.0);
  ASSERT_EQ(dist.type(), CV_32F);
  float at_edge = 1e9;
  for (int u = 95; u <= 104; u++) {
    at_edge = std::min(at_edge, dist.at<float>(50, u));
  }
  ASSERT_LT(at_edge, 0.5);
  const float d1 = dist.at<float>(50, 80);
  const float d2 = dist.at<float>(50, 70);
  ASSERT_NEAR(d2 - d1, 10.0, 1.0);
  ASSERT_FLOAT_EQ(dist.at<float>(50, 5), 30.0);
}

TEST(CalibCameraLidar, lidar_edge_points) {
  // The edge points of the scene include the outlines of the panels, the
  // occluding edges, and are a part of the points only
  DirectScene scene;
  CalibCameraLidar calib;
  ASSERT_OK(calib.add_camera("BrownConrady5", scene.res, scene.intrinsic));
  const LidarScan scan = scene.scan(eye(4), 100000);
  const auto &pts = scan.points;
  const std::vector<double> I = rank_intensities(scan.intensities);
  const Mat4 &T = scene.T_CL;
  const auto ids = lidar_edge_points(*calib.camera, T, pts, I, 0.5);
  ASSERT_GT(ids.size(), 500);
  ASSERT_LT(ids.size(), pts.size() / 2);

  // Some on the outline of the near panel, 1.8 m ahead, x in [-1.2, -0.4]
  int outline = 0;
  for (const int i : ids) {
    const Vec3 p_C = tf_point(T, pts[i]);
    const bool panel = std::abs(p_C.z() - 1.8) < 0.05;
    const double x = p_C.x();
    const bool side = std::min(std::abs(x + 1.2), std::abs(x + 0.4)) < 0.03;
    outline += (panel && side) ? 1 : 0;
  }
  ASSERT_GT(outline, 20);
}

TEST(CalibCameraLidar, refine_edges) {
  // Two views, from a guess 1 cm and 0.5 degrees off, refined on the edges
  // only, without matches
  DirectScene scene;
  CalibCameraLidar calib;
  ASSERT_OK(calib.add_camera("BrownConrady5", scene.res, scene.intrinsic));
  calib.init = CalibCameraLidar::Init::GUESS;
  calib.max_rounds = 3;
  calib.bootstrap = 10; // The covariance of 10 refits
  const Mat4 T_WC0 = eye(4);
  const Mat4 T_WC1 = tf(euler321(deg2rad(Vec3{0, 20, 0})), Vec3{-1, 0, 0});
  for (const Mat4 &T_WC : {T_WC0, T_WC1}) {
    calib.add_view(scene.image(T_WC), scene.scan(T_WC, 200000));
  }
  const Vec3 drpy = deg2rad(Vec3{0.5, -0.3, 0.3});
  const Mat4 dT = tf(euler321(drpy), Vec3{0.01, -0.005, 0.005});
  calib.extrinsic = tf_vec(scene.T_CL * dT);
  ASSERT_OK(calib.solve());
  ASSERT_EQ(calib.method(), "guess + edges");
  ASSERT_GT(calib.num_edge_points, 1000);
  ASSERT_GT(calib.sigma.minCoeff(), 0.0); // And a covariance
  ASSERT_LT((calib.covariance - calib.covariance.transpose()).norm(), 1e-12);

  const Mat4 error = tf_inv(scene.T_CL) * tf(calib.extrinsic);
  const double angle = Eigen::AngleAxisd(tf_rot(error)).angle();
  const double dist = tf_trans(error).norm();
  printf("error: %.4f deg, %.4f m\n", rad2deg(angle), dist);
  // Within 1 cm, as the NID's: the few edges of the scene and the 1 cm of
  // noise of its points constrain the translation less than the rotation
  ASSERT_LT(rad2deg(angle), 0.1);
  ASSERT_LT(dist, 0.01);
}

} // namespace cartesian
