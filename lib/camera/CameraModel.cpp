#include "CameraModel.hpp"

#include <algorithm>

#include "BrownConrady4.hpp"
#include "BrownConrady5.hpp"
#include "DoubleSphere.hpp"
#include "EUCM.hpp"
#include "KannalaBrandt4.hpp"
#include "KannalaBrandt5.hpp"
#include "Mei4.hpp"
#include "Mei5.hpp"
#include "Pinhole.hpp"
#include "UCM.hpp"

namespace cartesian {

/*******************************************************************************
 * PIXELS
 ******************************************************************************/

bool in_image(const Vec2i &res, const Vec2 &z) {
  const bool x_ok = (z.x() >= 0 && z.x() < res.x());
  const bool y_ok = (z.y() >= 0 && z.y() < res.y());
  return x_ok && y_ok;
}

Vec2 pinhole_pixel(const VecX &params, const Vec3 &ray) {
  const double depth = std::max(ray.z(), 1e-9);
  const double u = params(0) * ray.x() / depth + params(2);
  const double v = params(1) * ray.y() / depth + params(3);
  return Vec2{u, v};
}

/*******************************************************************************
 * CAMERA MODEL
 ******************************************************************************/

/** Create a camera model of type `T` */
template <typename T>
static CameraModel::Ptr make_model() {
  return std::make_shared<T>();
}

/** Camera models, `CameraModel::create` looks them up by their type */
static const std::vector<CameraModel::Ptr (*)()> camera_models{
    make_model<BrownConrady4>,
    make_model<BrownConrady5>,
    make_model<DoubleSphere>,
    make_model<EUCM>,
    make_model<KannalaBrandt4>,
    make_model<KannalaBrandt5>,
    make_model<Mei4>,
    make_model<Mei5>,
    make_model<Pinhole>,
    make_model<UCM>,
};

StatusOr<CameraModel::Ptr> CameraModel::create(const std::string &type) {
  for (const auto &make : camera_models) {
    auto model = make();
    if (model->type() == type) {
      return model;
    }
  }
  const char *t = type.c_str();
  return STATUS_ERROR(INVALID_ARGUMENT, "Unknown camera model [%s]!", t);
}

std::vector<std::string> CameraModel::types() {
  std::vector<std::string> types;
  for (const auto &make : camera_models) {
    types.push_back(make()->type());
  }
  return types;
}

VecX CameraModel::default_params(const Vec2i &res) const {
  const double focal = pinhole_focal(res.x(), 90.0);
  VecX params = VecX::Zero(num_params());
  params(0) = focal;
  params(1) = focal;
  params(2) = res.x() / 2.0;
  params(3) = res.y() / 2.0;
  return params;
}

Vec2 CameraModel::undistort(const VecX &params, const Vec2 &z) const {
  Vec3 ray;
  back_project(params, z, ray);
  return pinhole_pixel(params, ray);
}

} // namespace cartesian
