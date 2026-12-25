#include <gtest/gtest.h>

#include "camera/BrownConrady4.hpp"
#include "camera/CameraGeometry.hpp"
#include "camera/CameraModel.hpp"
#include "core/DataType.hpp"
#include "core/LinearAlgebra.hpp"
#include "core/Transform.hpp"
#include "factors/CameraFactor.hpp"

namespace cartesian {

static Vec7 setup_pose() {
  const Mat3 C_WB = euler321(Vec3{-M_PI / 2.0, 0.0, -M_PI / 2.0});
  const Vec3 r_WB{0.0, 0.0, 0.0};
  const Mat4 T_WB = tf(C_WB, r_WB);
  return tf_vec(T_WB);
}

static Vec3 setup_point() { return Vec3{1.0, 0.1, 0.2}; }

static Vec7 setup_camera_extrinsic() {
  const Mat3 C_BCi = euler321(Vec3{0.0, 0.0, 0.0});
  const Vec3 r_BCi{0.0, 0.0, 0.0};
  const Mat4 T_BCi = tf(C_BCi, r_BCi);
  return tf_vec(T_BCi);
}

static CameraGeometry::Ptr setup_camera_geometry(const int camera_index,
                                                 const Vec7 &extrinsic) {
  const Vec2i resolution{752, 480};
  const std::string camera_model = "BrownConrady4";

  // Intrinsic
  const double fx = 458.654;
  const double fy = 457.296;
  const double cx = 367.215;
  const double cy = 248.375;
  const double k1 = -0.28340811;
  const double k2 = 0.07395907;
  const double p1 = 0.00019359;
  const double p2 = 1.76187114e-05;

  VecX intrinsic;
  intrinsic.resize(8);
  intrinsic << fx, fy, cx, cy, k1, k2, p1, p2;

  const int id = camera_index;
  const auto &model = camera_model;
  return *CameraGeometry::create(id, model, resolution, intrinsic, extrinsic);
}

TEST(CameraFactor, evaluate) {
  // Setup
  auto pose = setup_pose();
  auto point = setup_point();
  auto cam_ext = setup_camera_extrinsic();
  auto cam_geom = setup_camera_geometry(0, cam_ext);

  // Simulate camera measurement
  const auto res = cam_geom->resolution;
  const auto camera = cam_geom->camera_model;
  const auto params = cam_geom->intrinsic;
  const Mat4 T_WB = tf(pose);
  const Mat4 T_BCi = tf(cam_ext);
  const Mat4 T_CiW = T_BCi.inverse() * T_WB.inverse();
  const Vec3 p_C = tf_point(T_CiW, point);
  Vec2 z{0.0, 0.0};
  ASSERT_EQ(camera->project(res, params, p_C, z), 0);

  // Create residual block
  const Mat2 covar = eye(2);
  auto r = CameraFactor::create(cam_geom, pose.data(), point.data(), z, covar);

  // Check Jacobians
  ASSERT_TRUE(r->check_jacobian(0, "J_pose"));
  ASSERT_TRUE(r->check_jacobian(1, "J_point"));
  ASSERT_TRUE(r->check_jacobian(2, "J_cam_ext"));
  ASSERT_TRUE(r->check_jacobian(3, "J_camera_intrinsic"));
}

TEST(CameraFactor, every_camera_model) {
  // The intrinsic parameter block has the size of the camera model
  auto pose = setup_pose();
  auto point = setup_point();
  auto cam_ext = setup_camera_extrinsic();
  const Vec2i res{752, 480};
  for (const auto &type : CameraModel::types()) {
    auto cam_geom = *CameraGeometry::create(0, type, res, VecX{}, cam_ext);
    const auto camera = cam_geom->camera_model;
    const Mat4 T_WB = tf(pose);
    const Mat4 T_BCi = tf(cam_ext);
    const Mat4 T_CiW = T_BCi.inverse() * T_WB.inverse();
    const Vec3 p_C = tf_point(T_CiW, point);
    Vec2 z{0.0, 0.0};
    ASSERT_EQ(camera->project(res, cam_geom->intrinsic, p_C, z), 0) << type;

    const Mat2 covar = eye(2);
    double *T = pose.data();
    auto r = CameraFactor::create(cam_geom, T, point.data(), z, covar);
    ASSERT_EQ(r->get_param_sizes()[3], camera->num_params()) << type;
    ASSERT_TRUE(r->check_jacobian(3, "J_camera_intrinsic")) << type;
  }
}

TEST(CameraFactor, invalid_projection_has_zero_residual_and_recovers) {
  auto pose = setup_pose();
  auto point = setup_point();
  auto cam_ext = setup_camera_extrinsic();
  auto cam_geom = setup_camera_geometry(0, cam_ext);

  // Measurement of the point in front of the camera
  const Mat4 T_CiW = tf(cam_ext).inverse() * tf(pose).inverse();
  Vec2 z{0.0, 0.0};
  const auto &model = cam_geom->camera_model;
  const auto &res = cam_geom->resolution;
  const Vec3 p_Ci = tf_point(T_CiW, point);
  ASSERT_EQ(model->project(res, cam_geom->intrinsic, p_Ci, z), 0);

  const Vec2 z_off = z + Vec2{5.0, -3.0};
  double *T_WB = pose.data();
  double *p_W = point.data();
  const auto factor = CameraFactor::create(cam_geom, T_WB, p_W, z_off, eye(2));

  const auto ptrs = factor->get_param_ptrs();
  Vec2 r;
  Eigen::Matrix<double, 2, 6, Eigen::RowMajor> J;
  J.setConstant(1.0);
  double *jacs[4] = {J.data(), nullptr, nullptr, nullptr};

  // In front of the camera
  ASSERT_TRUE(factor->eval(ptrs.data(), r.data(), jacs));
  ASSERT_TRUE(factor->valid);
  ASSERT_NEAR(r.norm(), Vec2(5.0, -3.0).norm(), 1e-6);

  // Behind the camera, the residual and Jacobians are zero
  const Vec3 point_valid = point;
  point = -point_valid;
  J.setConstant(1.0);
  ASSERT_TRUE(factor->eval(ptrs.data(), r.data(), jacs));
  ASSERT_FALSE(factor->valid);
  ASSERT_NEAR(r.norm(), 0.0, 1e-12);
  ASSERT_NEAR(J.norm(), 0.0, 1e-12);

  // Back in front of the camera, the factor is valid again
  point = point_valid;
  ASSERT_TRUE(factor->eval(ptrs.data(), r.data(), jacs));
  ASSERT_TRUE(factor->valid);
  ASSERT_NEAR(r.norm(), Vec2(5.0, -3.0).norm(), 1e-6);
}

} // namespace cartesian
