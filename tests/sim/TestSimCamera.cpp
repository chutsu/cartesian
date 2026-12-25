#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "camera/CameraModel.hpp"
#include "core/DataType.hpp"
#include "core/Geometry.hpp"
#include "sim/SimCamera.hpp"

namespace cartesian {

static void check_fov(const CameraGeometry &camera, const double fov) {
  // The horizontal image edge, through the principal point, sees `fov`
  const double w = camera.resolution.x();
  const Vec3 ray = camera.unit_ray(Vec2{w, camera.intrinsic(3)});
  ASSERT_NEAR(rad2deg(acos(ray.z())), fov / 2.0, 1e-3);
}

TEST(SimCamera, make_brown_conrady4_fov) {
  SimCamera sim_camera;
  sim_camera.fov = 90.0;
  const Vec4 dist{0.1, 0.01, 0.0, 0.0}; // Tangential is ignored at the edge
  const auto camera = sim_camera.make_brown_conrady4(dist);
  ASSERT_EQ(camera.camera_model->type(), "BrownConrady4");
  check_fov(camera, sim_camera.fov);
}

TEST(SimCamera, make_kannala_brandt4_fov) {
  SimCamera sim_camera;
  for (const double fov : {120.0, 180.0, 220.0}) {
    sim_camera.fov = fov;
    const Vec4 dist{0.01, 0.001, 0, 0};
    const auto camera = sim_camera.make_kannala_brandt4(dist);
    ASSERT_EQ(camera.camera_model->type(), "KannalaBrandt4");
    check_fov(camera, fov);
  }
}

TEST(SimCamera, make_mei_fov) {
  SimCamera sim_camera;
  for (const double fov : {120.0, 180.0, 200.0}) {
    sim_camera.fov = fov;
    const Vec4 dist{0.0, 0.0, 0, 0};
    const auto camera = sim_camera.make_mei4(0.9, dist);
    ASSERT_EQ(camera.camera_model->type(), "Mei4");
    ASSERT_EQ(camera.intrinsic.size(), 9);
    ASSERT_NEAR(camera.intrinsic(4), 0.9, 1e-12);
    check_fov(camera, fov);
  }
}

TEST(SimCamera, make_camera_fov) {
  // Every camera model, with the distortion of its default parameters
  SimCamera sim_camera;
  const Vec2i res = sim_camera.resolution;
  for (const auto &type : CameraModel::types()) {
    const auto model = *CameraModel::create(type);
    const VecX params = model->default_params(res);
    const VecX tail = params.tail(params.size() - 4);
    for (const double fov : {60.0, 90.0, 120.0}) {
      sim_camera.fov = fov;
      const auto made = sim_camera.make_camera(type, tail);
      ASSERT_OK(made);
      const CameraGeometry &camera = *made;
      ASSERT_EQ(camera.camera_model->type(), type);
      ASSERT_LT((camera.intrinsic.tail(tail.size()) - tail).norm(), 1e-12);
      check_fov(camera, fov);
    }
  }
}

TEST(SimCamera, make_camera_with_distortion) {
  SimCamera sim_camera;
  sim_camera.fov = 200.0;
  VecX tail(5);
  tail << 0.01, -0.002, 0.0005, 0.0, 0.0;
  const auto camera = sim_camera.make_camera("KannalaBrandt5", tail);
  ASSERT_OK(camera);
  check_fov(*camera, 200.0);

  // A pinhole camera cannot see 180 degrees or more
  sim_camera.fov = 180.0;
  const VecX dist = VecX::Zero(5);
  const std::string model = "BrownConrady5";
  ASSERT_NOT_OK(sim_camera.make_camera(model, dist));

  // The parameters must have the size of the model
  ASSERT_NOT_OK(sim_camera.make_camera("KannalaBrandt4", dist));
}

TEST(SimCamera, principal_point_and_focal_ratio) {
  SimCamera sim_camera;
  sim_camera.cx_offset = 4.0;
  sim_camera.cy_offset = -3.0;
  sim_camera.fy_ratio = 1.004;
  const auto camera = sim_camera.make_kannala_brandt4();
  const Vec2i &res = sim_camera.resolution;
  ASSERT_NEAR(camera.intrinsic(2), res.x() / 2.0 + 4.0, 1e-12);
  ASSERT_NEAR(camera.intrinsic(3), res.y() / 2.0 - 3.0, 1e-12);
  ASSERT_NEAR(camera.intrinsic(1) / camera.intrinsic(0), 1.004, 1e-12);
}

TEST(SimCamera, unit_ray_and_center) {
  const auto camera = SimCamera{}.make_brown_conrady4();
  const Vec2 center{camera.intrinsic(2), camera.intrinsic(3)};
  const Vec3 ray = camera.unit_ray(center);

  ASSERT_NEAR((ray - Vec3{0, 0, 1}).norm(), 0.0, 1e-9);
  ASSERT_NEAR(camera.unit_ray(Vec2{10, 20}).norm(), 1.0, 1e-9);
}

TEST(SimCamera, camera_is_monotonic) {
  const SimCamera sim_camera;
  ASSERT_TRUE(camera_is_monotonic(sim_camera.make_brown_conrady4()));

  // Strong distortion folds the image over
  ASSERT_FALSE(
      camera_is_monotonic(sim_camera.make_brown_conrady4(Vec4{-0.5, 0, 0, 0})));
}

} // namespace cartesian
