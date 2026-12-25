#include "DoubleSphere.hpp"

#include <algorithm>
#include <cmath>

#include "../core/LinearAlgebra.hpp"

namespace cartesian {

/** Parameter indices */
enum { FX = 0, FY, CX, CY, XI, ALPHA, NUM_PARAMS };

/** Largest angle behind the image plane that can be projected */
static double ds_fov_parameter(const double xi, const double alpha) {
  const double w1 = (alpha <= 0.5) ? alpha / (1 - alpha) : (1 - alpha) / alpha;
  return (w1 + xi) / sqrt(2.0 * w1 * xi + xi * xi + 1.0);
}

std::string DoubleSphere::type() const { return "DoubleSphere"; }

int DoubleSphere::project(const Vec2i &res,
                          const VecX &params,
                          const Vec3 &p_C,
                          Vec2 &z_hat) const {
  assert(params.size() == NUM_PARAMS);
  const double xi = params(XI);
  const double alpha = params(ALPHA);

  // Project to the first sphere, shift to the second sphere and project to
  // the normalized image plane
  const double x = p_C.x();
  const double y = p_C.y();
  const double d1 = p_C.norm();
  const double zs = xi * d1 + p_C.z();
  const double d2 = sqrt(x * x + y * y + zs * zs);
  const double denom = alpha * d2 + (1.0 - alpha) * zs;
  if (p_C.z() <= -(ds_fov_parameter(xi, alpha) * d1) || denom < 1e-12) {
    z_hat = Vec2{0.0, 0.0};
    return -1;
  }

  // Scale and center
  z_hat.x() = params(FX) * x / denom + params(CX);
  z_hat.y() = params(FY) * y / denom + params(CY);

  // Check projection is within image frame
  return in_image(res, z_hat) ? 0 : -1;
}

int DoubleSphere::num_params() const { return 6; }

VecX DoubleSphere::default_params(const Vec2i &res) const {
  // xi = 0 and alpha = 0.5 is a stereographic projection, which sees a
  // pinhole camera with the same focal length around the optical axis
  VecX params = CameraModel::default_params(res);
  params(XI) = 0.0;
  params(ALPHA) = 0.5;
  return params;
}

MatX DoubleSphere::project_jacobian(const VecX &params, const Vec3 &p_C) const {
  assert(params.size() == NUM_PARAMS);
  const double xi = params(XI);
  const double alpha = params(ALPHA);

  // Normalized point m = (x, y) / denom, with
  // denom = alpha * d2 + (1 - alpha) * zs, zs = xi * d1 + z
  const double x = p_C.x();
  const double y = p_C.y();
  const double d1 = p_C.norm();
  const double zs = xi * d1 + p_C.z();
  const double d2 = sqrt(x * x + y * y + zs * zs);
  const double denom = alpha * d2 + (1.0 - alpha) * zs;
  const Vec2 m{x / denom, y / denom};

  const Vec3 e_z{0.0, 0.0, 1.0};
  const Vec3 zs_jac = xi * p_C / d1 + e_z;
  const Vec3 d2_jac = (Vec3{x, y, 0.0} + zs * zs_jac) / d2;
  const Vec3 denom_jac = alpha * d2_jac + (1.0 - alpha) * zs_jac;

  Mat<2, 3> J_m;
  J_m.row(0) = (Vec3{1.0, 0.0, 0.0} - m.x() * denom_jac).transpose() / denom;
  J_m.row(1) = (Vec3{0.0, 1.0, 0.0} - m.y() * denom_jac).transpose() / denom;

  const Vec2 focal{params(FX), params(FY)};
  MatX J = focal.asDiagonal() * J_m;
  return J;
}

MatX DoubleSphere::params_jacobian(const VecX &params, const Vec3 &p_C) const {
  assert(params.size() == NUM_PARAMS);
  const double xi = params(XI);
  const double alpha = params(ALPHA);

  const double x = p_C.x();
  const double y = p_C.y();
  const double d1 = p_C.norm();
  const double zs = xi * d1 + p_C.z();
  const double d2 = sqrt(x * x + y * y + zs * zs);
  const double denom = alpha * d2 + (1.0 - alpha) * zs;
  const Vec2 m{x / denom, y / denom};
  const Vec2 focal{params(FX), params(FY)};

  MatX J = zeros(2, NUM_PARAMS);
  J(0, FX) = m.x();
  J(1, FY) = m.y();
  J(0, CX) = 1.0;
  J(1, CY) = 1.0;

  // d m / d xi = -m * (d denom / d xi) / denom, with d zs / d xi = d1
  const double denom_xi = alpha * zs * d1 / d2 + (1.0 - alpha) * d1;
  J.col(XI) = focal.asDiagonal() * (-m * denom_xi / denom);

  // d m / d alpha = -m * (d2 - zs) / denom
  const Vec2 m_alpha = -m * (d2 - zs) / denom;
  J.col(ALPHA) = focal.asDiagonal() * m_alpha;

  return J;
}

void DoubleSphere::back_project(const VecX &params,
                                const Vec2 &x,
                                Vec3 &ray) const {
  assert(params.size() == NUM_PARAMS);
  const double xi = params(XI);
  const double alpha = params(ALPHA);

  // Normalized image point
  const double mx = (x.x() - params(CX)) / params(FX);
  const double my = (x.y() - params(CY)) / params(FY);
  const double r2 = mx * mx + my * my;

  // Lift to the second sphere
  const double s = sqrt(std::max(0.0, 1.0 - (2.0 * alpha - 1.0) * r2));
  const double mz = (1.0 - alpha * alpha * r2) / (alpha * s + 1.0 - alpha);

  // Shift to the first sphere, the ray is of unit length
  const double mz2 = mz * mz;
  const double t = sqrt(std::max(0.0, mz2 + (1.0 - xi * xi) * r2));
  const double scale = (mz * xi + t) / (mz2 + r2);
  ray = Vec3{scale * mx, scale * my, scale * mz - xi};
}

} // namespace cartesian
