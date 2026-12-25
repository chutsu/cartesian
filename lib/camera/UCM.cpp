#include "UCM.hpp"

#include <algorithm>
#include <cmath>

#include "../core/LinearAlgebra.hpp"

namespace cartesian {

/** Parameter indices */
enum { FX = 0, FY, CX, CY, ALPHA, NUM_PARAMS };

/** Largest angle behind the image plane that can be projected */
static double ucm_fov_parameter(const double alpha) {
  return (alpha <= 0.5) ? alpha / (1.0 - alpha) : (1.0 - alpha) / alpha;
}

std::string UCM::type() const { return "UCM"; }

int UCM::project(const Vec2i &res,
                 const VecX &params,
                 const Vec3 &p_C,
                 Vec2 &z_hat) const {
  assert(params.size() == NUM_PARAMS);
  const double alpha = params(ALPHA);

  // Project to the normalized image plane
  const double d = p_C.norm();
  const double denom = alpha * d + (1.0 - alpha) * p_C.z();
  if (p_C.z() <= -(ucm_fov_parameter(alpha) * d) || denom < 1e-12) {
    z_hat = Vec2{0.0, 0.0};
    return -1;
  }

  // Scale and center
  z_hat.x() = params(FX) * p_C.x() / denom + params(CX);
  z_hat.y() = params(FY) * p_C.y() / denom + params(CY);

  // Check projection is within image frame
  return in_image(res, z_hat) ? 0 : -1;
}

int UCM::num_params() const { return 5; }

VecX UCM::default_params(const Vec2i &res) const {
  // alpha = 0.5 is a stereographic projection, which sees a pinhole camera
  // with the same focal length around the optical axis
  VecX params = CameraModel::default_params(res);
  params(ALPHA) = 0.5;
  return params;
}

MatX UCM::project_jacobian(const VecX &params, const Vec3 &p_C) const {
  assert(params.size() == NUM_PARAMS);
  const double alpha = params(ALPHA);

  // Normalized point m = (x, y) / denom, denom = alpha * d + (1 - alpha) * z
  const double d = p_C.norm();
  const double denom = alpha * d + (1.0 - alpha) * p_C.z();
  const Vec2 m{p_C.x() / denom, p_C.y() / denom};
  const Vec3 e_z{0.0, 0.0, 1.0};
  const Vec3 denom_jac = alpha * p_C / d + (1.0 - alpha) * e_z;

  Mat<2, 3> J_m;
  J_m.row(0) = (Vec3{1.0, 0.0, 0.0} - m.x() * denom_jac).transpose() / denom;
  J_m.row(1) = (Vec3{0.0, 1.0, 0.0} - m.y() * denom_jac).transpose() / denom;

  const Vec2 focal{params(FX), params(FY)};
  MatX J = focal.asDiagonal() * J_m;
  return J;
}

MatX UCM::params_jacobian(const VecX &params, const Vec3 &p_C) const {
  assert(params.size() == NUM_PARAMS);
  const double alpha = params(ALPHA);

  const double d = p_C.norm();
  const double denom = alpha * d + (1.0 - alpha) * p_C.z();
  const Vec2 m{p_C.x() / denom, p_C.y() / denom};
  const Vec2 focal{params(FX), params(FY)};

  MatX J = zeros(2, NUM_PARAMS);
  J(0, FX) = m.x();
  J(1, FY) = m.y();
  J(0, CX) = 1.0;
  J(1, CY) = 1.0;

  // d m / d alpha = -m * (d - z) / denom
  const Vec2 m_alpha = -m * (d - p_C.z()) / denom;
  J.col(ALPHA) = focal.asDiagonal() * m_alpha;

  return J;
}

void UCM::back_project(const VecX &params, const Vec2 &x, Vec3 &ray) const {
  assert(params.size() == NUM_PARAMS);
  const double alpha = params(ALPHA);

  // Normalized image point, as of the unified camera model with
  // xi = alpha / (1 - alpha), p = (1 - alpha) * m
  const double mx = (x.x() - params(CX)) / params(FX);
  const double my = (x.y() - params(CY)) / params(FY);
  const Vec2 p = (1.0 - alpha) * Vec2{mx, my};
  const double xi = alpha / (1.0 - alpha);

  // Lift to the unit sphere
  const double r2 = p.squaredNorm();
  const double s = sqrt(std::max(0.0, 1.0 + (1.0 - xi * xi) * r2));
  const double lambda = (xi + s) / (r2 + 1.0);
  ray = Vec3{lambda * p.x(), lambda * p.y(), lambda - xi};
}

} // namespace cartesian
