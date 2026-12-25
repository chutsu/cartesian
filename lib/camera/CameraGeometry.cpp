#include "CameraGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <memory>

#include "../core/Geometry.hpp"
#include "../core/Macros.hpp"

#include "CameraModel.hpp"

namespace cartesian {

/** Intrinsics of `model`, the default ones if `intrinsic` is empty */
static VecX init_intrinsic(const CameraModel &model,
                           const Vec2i &res,
                           const VecX &intrinsic) {
  if (intrinsic.size() == 0) {
    return model.default_params(res);
  }
  if (intrinsic.size() != model.num_params()) {
    const auto type = model.type();
    const int n = model.num_params();
    const int size = intrinsic.size();
    FATAL("%s has %d parameters, not %d!", type.c_str(), n, size);
  }
  return intrinsic;
}

CameraGeometry::CameraGeometry(const int camera_id,
                               const std::string &model,
                               const Vec2i &resolution,
                               const VecX &intrinsic,
                               const VecX &extrinsic)
    : camera_id{camera_id}, camera_model{CameraModel::create(model)},
      resolution{resolution}, intrinsic{init_intrinsic(*camera_model,
                                                       resolution,
                                                       intrinsic)},
      extrinsic{extrinsic} {}

CameraGeometry::Ptr CameraGeometry::create(const int camera_id,
                                           const std::string &model,
                                           const Vec2i &resolution,
                                           const VecX &intrinsic,
                                           const VecX &extrinsic) {
  return std::make_shared<CameraGeometry>(camera_id,
                                          model,
                                          resolution,
                                          intrinsic,
                                          extrinsic);
}

void CameraGeometry::set_extrinsic(const Mat4 &transform) {
  const Vec7 data = tf_vec(transform);
  for (int i = 0; i < 7; ++i) {
    extrinsic(i) = data(i);
  }
}

int CameraGeometry::project(const Vec3 &p_C, Vec2 &z_hat) const {
  return camera_model->project(resolution, intrinsic, p_C, z_hat);
}

MatX CameraGeometry::project_jacobian(const Vec3 &p_C) const {
  return camera_model->project_jacobian(intrinsic, p_C);
}

MatX CameraGeometry::params_jacobian(const Vec3 &p_C) const {
  return camera_model->params_jacobian(intrinsic, p_C);
}

void CameraGeometry::back_project(const Vec2 &x, Vec3 &ray) const {
  camera_model->back_project(intrinsic, x, ray);
}

Vec3 CameraGeometry::unit_ray(const Vec2 &x) const {
  Vec3 ray;
  back_project(x, ray);
  return ray;
}

Vec2 CameraGeometry::undistort(const Vec2 &z) const {
  return camera_model->undistort(intrinsic, z);
}

/** Difference between the estimated and ground truth projections [px] */
void model_error(const CameraGeometry &gt,
                 const CameraGeometry &est,
                 const double max_theta,
                 double &rmse,
                 double &max_err) {
  double sse = 0.0;
  int n = 0;
  max_err = 0.0;
  for (double v = 0.0; v < gt.resolution.y(); v += 8.0) {
    for (double u = 0.0; u < gt.resolution.x(); u += 8.0) {
      const Vec2 z{u, v};
      const Vec3 ray = gt.unit_ray(z);
      if (rad2deg(acos(ray.z())) > max_theta) {
        continue;
      }

      Vec2 z_est;
      est.project(ray, z_est);
      const double err = (z_est - z).norm();
      if (std::isfinite(err) == false) {
        rmse = NAN;
        max_err = NAN;
        return;
      }
      sse += err * err;
      max_err = std::max(max_err, err);
      n++;
    }
  }
  rmse = (n > 0) ? sqrt(sse / n) : NAN;
}

} // namespace cartesian
