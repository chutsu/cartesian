#include <algorithm>
#include <vector>

#include <gtest/gtest.h>

#include "camera/CameraGeometry.hpp"
#include "camera/DoubleSphere.hpp"
#include "camera/UCM.hpp"
#include "core/DataType.hpp"
#include "core/Geometry.hpp"
#include "core/LinearAlgebra.hpp"
#include "core/Statistics.hpp"

namespace cartesian {

/** Parameters of DoubleSphere, `shape` are the parameters after cx and cy */
static VecX make_params(const double fx, const VecX &shape) {
  VecX params(4 + shape.size());
  params << fx, fx * 1.01, 376.0, 240.0, shape;
  return params;
}

/** Shape parameters to test, after cx and cy */
static std::vector<VecX> shapes() {
  std::vector<VecX> shapes;
  shapes.push_back(Vec2{0.0, 0.5});
  shapes.push_back(Vec2{-0.2, 0.6});
  shapes.push_back(Vec2{0.3, 0.4});
  shapes.push_back(Vec2{0.1, 0.65});
  return shapes;
}

static Vec3 random_point(const double max_angle_deg) {
  // Direction within max_angle_deg of the optical axis, at a random distance
  const double theta = deg2rad(randf(0.0, max_angle_deg));
  const double phi = randf(-M_PI, M_PI);
  const Vec3 dir{sin(theta) * cos(phi), sin(theta) * sin(phi), cos(theta)};
  return dir * randf(0.5, 5.0);
}

TEST(DoubleSphere, type) {
  DoubleSphere model;
  ASSERT_EQ(model.type(), "DoubleSphere");
}

TEST(DoubleSphere, ucm_when_xi_is_zero) {
  const Vec2i res{752, 480};
  const VecX params = make_params(250.0, Vec2{0.0, 0.6});
  VecX params_ucm = params.head<5>();
  params_ucm(4) = params(5);

  DoubleSphere model;
  UCM model_ucm;
  for (int i = 0; i < 50; ++i) {
    const Vec3 p = random_point(100.0);
    Vec2 z;
    Vec2 z_ucm;
    const int status = model.project(res, params, p, z);
    ASSERT_EQ(status, model_ucm.project(res, params_ucm, p, z_ucm));
    if (status == 0) {
      ASSERT_LT((z - z_ucm).norm(), 1e-9);
    }
  }
}

TEST(DoubleSphere, project_and_back_project) {
  DoubleSphere model;
  const Vec2i res{752, 480};

  // Rays up to 100 degrees off the optical axis, for different shapes
  for (const auto &shape : shapes()) {
    const VecX params = make_params(250.0, shape);
    int num_valid = 0;
    for (int i = 0; i < 200; ++i) {
      const Vec3 p = random_point(100.0);
      Vec2 z;
      if (model.project(res, params, p, z) != 0) {
        continue;
      }

      Vec3 ray;
      model.back_project(params, z, ray);
      ASSERT_NEAR(ray.norm(), 1.0, 1e-9);
      ASSERT_LT((ray - p.normalized()).norm(), 1e-6) << shape.transpose();
      num_valid++;
    }
    ASSERT_GT(num_valid, 20) << shape.transpose();
  }
}

TEST(DoubleSphere, rays_beyond_90_degrees) {
  // A stereographic projection sees rays more than 90 degrees off the optical
  // axis
  DoubleSphere model;
  const VecX params = make_params(100.0, Vec2{0.0, 0.5});

  const Vec3 p{sin(deg2rad(110.0)), 0.0, cos(deg2rad(110.0))};
  Vec2 z;
  ASSERT_EQ(model.project(Vec2i{752, 480}, params, p, z), 0);
  ASSERT_GT(z.x(), params(2));

  Vec3 ray;
  model.back_project(params, z, ray);
  ASSERT_LT(ray.z(), 0.0);
  ASSERT_LT((ray - p).norm(), 1e-9);
}

TEST(DoubleSphere, point_behind_camera) {
  DoubleSphere model;
  const Vec2i res{752, 480};
  for (const auto &shape : shapes()) {
    const VecX params = make_params(250.0, shape);
    const Vec3 p{0.0, 0.0, -1.0};
    Vec2 z;
    ASSERT_NE(model.project(res, params, p, z), 0) << shape.transpose();
  }
}

TEST(DoubleSphere, project_jacobian) {
  DoubleSphere model;
  const Vec2i res{752, 480};
  const double h = 1e-6;

  for (const auto &shape : shapes()) {
    const VecX params = make_params(250.0, shape);
    for (int i = 0; i < 20; ++i) {
      const Vec3 p = random_point(70.0);
      const MatX J = model.project_jacobian(params, p);
      ASSERT_EQ(J.rows(), 2);
      ASSERT_EQ(J.cols(), 3);

      MatX J_fd = zeros(2, 3);
      for (int k = 0; k < 3; ++k) {
        Vec3 p_plus = p;
        Vec3 p_minus = p;
        p_plus(k) += h;
        p_minus(k) -= h;
        Vec2 z_plus, z_minus;
        model.project(res, params, p_plus, z_plus);
        model.project(res, params, p_minus, z_minus);
        J_fd.col(k) = (z_plus - z_minus) / (2.0 * h);
      }
      ASSERT_LT((J - J_fd).norm(), 1e-4 * std::max(1.0, J_fd.norm()));
    }
  }
}

TEST(DoubleSphere, params_jacobian) {
  DoubleSphere model;
  const Vec2i res{752, 480};
  const double h = 1e-6;

  for (const auto &shape : shapes()) {
    const VecX params = make_params(250.0, shape);
    const int n = params.size();
    for (int i = 0; i < 20; ++i) {
      const Vec3 p = random_point(70.0);
      const MatX J = model.params_jacobian(params, p);
      ASSERT_EQ(J.rows(), 2);
      ASSERT_EQ(J.cols(), 6);

      MatX J_fd = zeros(2, n);
      for (int k = 0; k < n; ++k) {
        VecX params_plus = params;
        VecX params_minus = params;
        params_plus(k) += h;
        params_minus(k) -= h;
        Vec2 z_plus, z_minus;
        model.project(res, params_plus, p, z_plus);
        model.project(res, params_minus, p, z_minus);
        J_fd.col(k) = (z_plus - z_minus) / (2.0 * h);
      }
      ASSERT_LT((J - J_fd).norm(), 1e-4 * std::max(1.0, J_fd.norm()));
    }
  }
}

TEST(DoubleSphere, undistort) {
  // Undistorting gives the pixel of a pinhole camera with the same fx, fy, cx,
  // and cy, for the same ray
  DoubleSphere model;
  const Vec2i res{752, 480};
  const VecX params = make_params(250.0, shapes().back());

  for (int i = 0; i < 50; ++i) {
    const Vec3 p = random_point(60.0);
    Vec2 z;
    if (model.project(res, params, p, z) != 0) {
      continue;
    }
    const Vec2 z_undist = model.undistort(params, z);
    ASSERT_NEAR(z_undist.x(), params(0) * p.x() / p.z() + params(2), 1e-5);
    ASSERT_NEAR(z_undist.y(), params(1) * p.y() / p.z() + params(3), 1e-5);
  }
}

TEST(DoubleSphere, camera_geometry) {
  CameraGeometry camera{0, "DoubleSphere", Vec2i{752, 480}, VecX{}};
  ASSERT_EQ(camera.camera_model->type(), "DoubleSphere");
  ASSERT_EQ(camera.intrinsic.size(), 6);
  ASSERT_NEAR(camera.intrinsic(2), 376.0, 1e-9);
  ASSERT_NEAR(camera.intrinsic(3), 240.0, 1e-9);
  ASSERT_NEAR(camera.intrinsic(4), 0.0, 1e-9);
  ASSERT_NEAR(camera.intrinsic(5), 0.5, 1e-9);

  // The default camera sees the same around the optical axis as a pinhole
  // camera with a 90 degree field of view
  const Vec3 p{0.01, 0.0, 1.0};
  Vec2 z;
  ASSERT_EQ(camera.project(p, z), 0);
  ASSERT_NEAR(z.x() - 376.0, 376.0 * 0.01, 0.05);
}

} // namespace cartesian
