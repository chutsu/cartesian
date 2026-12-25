#include <algorithm>
#include <string>

#include <gtest/gtest.h>

#include "../AssertStatus.hpp"

#include "camera/CameraGeometry.hpp"
#include "camera/CameraModel.hpp"
#include "core/DataType.hpp"
#include "core/LinearAlgebra.hpp"

namespace cartesian {

TEST(CameraModel, in_image) {
  const Vec2i res{752, 480};
  ASSERT_TRUE(in_image(res, Vec2{0.0, 0.0}));
  ASSERT_TRUE(in_image(res, Vec2{751.9, 479.9}));
  ASSERT_FALSE(in_image(res, Vec2{752.0, 10.0}));
  ASSERT_FALSE(in_image(res, Vec2{10.0, 480.0}));
  ASSERT_FALSE(in_image(res, Vec2{-0.1, 10.0}));
}

TEST(CameraModel, pinhole_pixel) {
  const Vec4 params{400.0, 410.0, 376.0, 240.0};
  const Vec3 ray = Vec3{0.1, -0.2, 2.0}.normalized();
  const Vec2 z = pinhole_pixel(params, ray);
  ASSERT_NEAR(z.x(), 400.0 * 0.05 + 376.0, 1e-9);
  ASSERT_NEAR(z.y(), 410.0 * -0.1 + 240.0, 1e-9);
}

TEST(CameraModel, create) {
  for (const auto &type : CameraModel::types()) {
    const auto model = CameraModel::create(type);
    ASSERT_OK(model);
    ASSERT_EQ((*model)->type(), type);
  }
  ASSERT_NOT_OK(CameraModel::create("Unknown"));
}

TEST(CameraModel, default_params) {
  // Every model sees the same as a pinhole camera with a 90 degree field of
  // view around the optical axis, by default
  const Vec2i res{752, 480};
  const Vec3 p{0.01, -0.02, 1.0};
  for (const auto &type : CameraModel::types()) {
    const auto model = *CameraModel::create(type);
    const VecX params = model->default_params(res);
    ASSERT_EQ(params.size(), model->num_params()) << type;

    Vec2 z;
    ASSERT_EQ(model->project(res, params, p, z), 0) << type;
    ASSERT_NEAR(z.x(), 376.0 * 0.01 + 376.0, 0.05) << type;
    ASSERT_NEAR(z.y(), 376.0 * -0.02 + 240.0, 0.05) << type;
  }
}

TEST(CameraModel, jacobian_sizes) {
  const Vec2i res{752, 480};
  const Vec3 p{0.1, -0.2, 1.0};
  for (const auto &type : CameraModel::types()) {
    const auto model = *CameraModel::create(type);
    const VecX params = model->default_params(res);
    const MatX J_point = model->project_jacobian(params, p);
    const MatX J_params = model->params_jacobian(params, p);
    ASSERT_EQ(J_point.rows(), 2) << type;
    ASSERT_EQ(J_point.cols(), 3) << type;
    ASSERT_EQ(J_params.rows(), 2) << type;
    ASSERT_EQ(J_params.cols(), model->num_params()) << type;
  }
}

TEST(CameraModel, undistort) {
  // Undistorting gives the pixel of a pinhole camera with the same fx, fy, cx,
  // and cy, for the same ray
  const Vec2i res{752, 480};
  const Vec3 p{0.3, -0.2, 1.0};
  for (const auto &type : CameraModel::types()) {
    const auto model = *CameraModel::create(type);
    const VecX params = model->default_params(res);
    Vec2 z;
    ASSERT_EQ(model->project(res, params, p, z), 0) << type;

    const Vec2 z_undist = model->undistort(params, z);
    ASSERT_NEAR(z_undist.x(), params(0) * 0.3 + params(2), 1e-6) << type;
    ASSERT_NEAR(z_undist.y(), params(1) * -0.2 + params(3), 1e-6) << type;
  }
}

TEST(CameraModel, camera_geometry) {
  const Vec2i res{752, 480};
  for (const auto &type : CameraModel::types()) {
    const CameraGeometry camera{0, type, res, VecX{}};
    const auto model = camera.camera_model;
    ASSERT_EQ(model->type(), type);
    ASSERT_EQ(camera.intrinsic.size(), model->num_params());
    ASSERT_LT((camera.intrinsic - model->default_params(res)).norm(), 1e-12);

    // The intrinsics must have the size of the model, an error of `create` and
    // fatal in the constructor
    const VecX wrong = VecX::Zero(model->num_params() + 1);
    ASSERT_NOT_OK(CameraGeometry::create(0, type, res, wrong));
    EXPECT_DEATH(CameraGeometry(0, type, res, wrong), "parameters");
  }
}

} // namespace cartesian
