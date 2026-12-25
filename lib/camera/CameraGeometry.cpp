#include "CameraGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <memory>

#include "../core/Geometry.hpp"
#include "../core/Macros.hpp"

#include "CameraModel.hpp"

namespace cartesian {

/** Check that `intrinsic` are the parameters of `model`, or empty */
static Status check_intrinsic(const CameraModel &model, const VecX &intrinsic) {
  const int n = model.num_params();
  const int size = intrinsic.size();
  if (size != 0 && size != n) {
    const auto type = model.type();
    const char *t = type.c_str();
    return STATUS_ERROR(INVALID_ARGUMENT, "%s takes %d params!", t, n);
  }
  return {};
}

/** Camera model of `type`, fatal if there is none */
static CameraModel::Ptr camera_model_of(const std::string &type) {
  const auto model = CameraModel::create(type);
  if (model.ok() == false) {
    FATAL("%s", model.status.error.c_str());
  }
  return *model;
}

/** Intrinsics of `model`, the default ones if `intrinsic` is empty */
static VecX init_intrinsic(const CameraModel &model,
                           const Vec2i &res,
                           const VecX &intrinsic) {
  const Status status = check_intrinsic(model, intrinsic);
  if (status.ok() == false) {
    FATAL("%s", status.error.c_str());
  }
  if (intrinsic.size() == 0) {
    return model.default_params(res);
  }
  return intrinsic;
}

/*******************************************************************************
 * CAMERA
 ******************************************************************************/

CameraGeometry::CameraGeometry(const int camera_id,
                               const std::string &model,
                               const Vec2i &resolution,
                               const VecX &intrinsic,
                               const VecX &extrinsic)
    : camera_id{camera_id}, camera_model{camera_model_of(model)},
      resolution{resolution}, intrinsic{init_intrinsic(*camera_model,
                                                       resolution,
                                                       intrinsic)},
      extrinsic{extrinsic} {}

StatusOr<CameraGeometry::Ptr> CameraGeometry::create(const int camera_id,
                                                     const std::string &model,
                                                     const Vec2i &resolution,
                                                     const VecX &intrinsic,
                                                     const VecX &extrinsic) {
  ASSIGN_OR_RETURN(const auto camera_model, CameraModel::create(model));
  RETURN_IF_ERROR(check_intrinsic(*camera_model, intrinsic));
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

/*******************************************************************************
 * EVALUATION
 ******************************************************************************/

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
