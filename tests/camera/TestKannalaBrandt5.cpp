#include <algorithm>

#include <gtest/gtest.h>

#include "camera/CameraGeometry.hpp"
#include "camera/KannalaBrandt4.hpp"
#include "camera/KannalaBrandt5.hpp"
#include "core/DataType.hpp"
#include "core/Geometry.hpp"
#include "core/LinearAlgebra.hpp"
#include "core/Statistics.hpp"

namespace cartesian {

/** Parameters fx, fy, cx, cy, k1..k5 */
static VecX make_params(const double fx) {
  VecX params(9);
  params << fx, fx * 1.01, 376.0, 240.0, 0.02, -0.01, 0.003, -0.0005, 0.0001;
  return params;
}

static Vec3 random_point(const double max_angle_deg) {
  // Direction within max_angle_deg of the optical axis, at a random distance
  const double theta = deg2rad(randf(0.0, max_angle_deg));
  const double phi = randf(-M_PI, M_PI);
  const Vec3 dir{sin(theta) * cos(phi), sin(theta) * sin(phi), cos(theta)};
  return dir * randf(0.5, 5.0);
}

/** Finite difference Jacobian of the projection w.r.t. the point */
static MatX point_jacobian_fd(const CameraModel &model,
                              const VecX &params,
                              const Vec3 &p) {
  const Vec2i res{752, 480};
  const double h = 1e-6;
  MatX J = zeros(2, 3);
  for (int k = 0; k < 3; ++k) {
    Vec3 p_plus = p;
    Vec3 p_minus = p;
    p_plus(k) += h;
    p_minus(k) -= h;
    Vec2 z_plus, z_minus;
    model.project(res, params, p_plus, z_plus);
    model.project(res, params, p_minus, z_minus);
    J.col(k) = (z_plus - z_minus) / (2.0 * h);
  }
  return J;
}

/** Finite difference Jacobian of the projection w.r.t. the parameters */
static MatX params_jacobian_fd(const CameraModel &model,
                               const VecX &params,
                               const Vec3 &p) {
  const Vec2i res{752, 480};
  const double h = 1e-6;
  const int n = params.size();
  MatX J = zeros(2, n);
  for (int k = 0; k < n; ++k) {
    VecX params_plus = params;
    VecX params_minus = params;
    params_plus(k) += h;
    params_minus(k) -= h;
    Vec2 z_plus, z_minus;
    model.project(res, params_plus, p, z_plus);
    model.project(res, params_minus, p, z_minus);
    J.col(k) = (z_plus - z_minus) / (2.0 * h);
  }
  return J;
}

TEST(KannalaBrandt5, type) {
  KannalaBrandt5 model;
  ASSERT_EQ(model.type(), "KannalaBrandt5");
}

TEST(KannalaBrandt5, kannala_brandt4_when_k5_is_zero) {
  const Vec2i res{752, 480};
  VecX params = make_params(190.0);
  params(8) = 0.0;
  const VecX params4 = params.head<8>();

  KannalaBrandt5 model;
  KannalaBrandt4 model4;
  for (int i = 0; i < 50; ++i) {
    const Vec3 p = random_point(100.0);
    Vec2 z;
    Vec2 z4;
    const int status = model.project(res, params, p, z);
    ASSERT_EQ(status, model4.project(res, params4, p, z4));
    ASSERT_LT((z - z4).norm(), 1e-9);
  }
}

TEST(KannalaBrandt5, rays_beyond_90_degrees) {
  KannalaBrandt5 model;
  const VecX params = make_params(150.0);
  const Vec3 p{sin(deg2rad(110.0)), 0.0, cos(deg2rad(110.0))};
  Vec2 z;
  ASSERT_EQ(model.project(Vec2i{752, 480}, params, p, z), 0);
  ASSERT_GT(z.x(), params(2));

  Vec3 ray;
  model.back_project(params, z, ray);
  ASSERT_LT(ray.z(), 0.0);
  ASSERT_LT((ray - p).norm(), 1e-9);
}

TEST(KannalaBrandt5, project_and_back_project) {
  KannalaBrandt5 model;
  const Vec2i res{752, 480};
  const VecX params = make_params(190.0);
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
    ASSERT_LT((ray - p.normalized()).norm(), 1e-6);
    num_valid++;
  }
  ASSERT_GT(num_valid, 20);
}

TEST(KannalaBrandt5, project_jacobian) {
  KannalaBrandt5 model;
  const VecX params = make_params(190.0);
  for (int i = 0; i < 20; ++i) {
    const Vec3 p = random_point(40.0);
    const MatX J = model.project_jacobian(params, p);
    const MatX J_fd = point_jacobian_fd(model, params, p);
    ASSERT_EQ(J.rows(), 2);
    ASSERT_EQ(J.cols(), 3);
    ASSERT_LT((J - J_fd).norm(), 1e-4 * std::max(1.0, J_fd.norm()));
  }
}

TEST(KannalaBrandt5, params_jacobian) {
  KannalaBrandt5 model;
  const VecX params = make_params(190.0);
  for (int i = 0; i < 20; ++i) {
    const Vec3 p = random_point(40.0);
    const MatX J = model.params_jacobian(params, p);
    const MatX J_fd = params_jacobian_fd(model, params, p);
    ASSERT_EQ(J.rows(), 2);
    ASSERT_EQ(J.cols(), 9);
    ASSERT_LT((J - J_fd).norm(), 1e-4 * std::max(1.0, J_fd.norm()));
  }
}

TEST(KannalaBrandt5, undistort) {
  // Undistorting gives the pixel of a pinhole camera with the same fx, fy, cx,
  // and cy, for the same ray
  KannalaBrandt5 model;
  const Vec2i res{752, 480};
  const VecX params = make_params(190.0);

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

TEST(KannalaBrandt5, camera_geometry) {
  CameraGeometry camera{0, "KannalaBrandt5", Vec2i{752, 480}, VecX{}};
  ASSERT_EQ(camera.camera_model->type(), "KannalaBrandt5");
  ASSERT_EQ(camera.intrinsic.size(), 9);
  ASSERT_NEAR(camera.intrinsic(2), 376.0, 1e-9);
  ASSERT_NEAR(camera.intrinsic(3), 240.0, 1e-9);
  ASSERT_NEAR(camera.intrinsic.tail<5>().norm(), 0.0, 1e-12);

  // The default camera sees the same around the optical axis as a pinhole
  // camera with a 90 degree field of view
  const Vec3 p{0.01, 0.0, 1.0};
  Vec2 z;
  ASSERT_EQ(camera.project(p, z), 0);
  ASSERT_NEAR(z.x() - 376.0, 376.0 * 0.01, 0.05);
}

} // namespace cartesian
