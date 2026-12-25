#include "EUCM.hpp"

#include <algorithm>
#include <cmath>

#include "../core/LinearAlgebra.hpp"

namespace cartesian {

/** Parameter indices */
enum { FX = 0, FY, CX, CY, ALPHA, BETA, NUM_PARAMS };

/** Largest angle behind the image plane that can be projected */
static double eucm_fov_parameter(const double alpha) {
  return (alpha <= 0.5) ? alpha / (1.0 - alpha) : (1.0 - alpha) / alpha;
}

/** Distance `d` to the point on the ellipsoid of `beta` */
static double eucm_distance(const double beta, const Vec3 &p_C) {
  const double rho2 = p_C.x() * p_C.x() + p_C.y() * p_C.y();
  return sqrt(beta * rho2 + p_C.z() * p_C.z());
}

std::string EUCM::type() const { return "EUCM"; }

int EUCM::project(const Vec2i &res,
                  const VecX &params,
                  const Vec3 &p_C,
                  Vec2 &z_hat) const {
  assert(params.size() == NUM_PARAMS);
  const double alpha = params(ALPHA);
  const double beta = params(BETA);

  // Project to the normalized image plane
  const double d = eucm_distance(beta, p_C);
  const double denom = alpha * d + (1.0 - alpha) * p_C.z();
  if (p_C.z() <= -(eucm_fov_parameter(alpha) * d) || denom < 1e-12) {
    z_hat = Vec2{0.0, 0.0};
    return -1;
  }

  // Scale and center
  z_hat.x() = params(FX) * p_C.x() / denom + params(CX);
  z_hat.y() = params(FY) * p_C.y() / denom + params(CY);

  // Check projection is within image frame
  return in_image(res, z_hat) ? 0 : -1;
}

int EUCM::num_params() const { return 6; }

VecX EUCM::default_params(const Vec2i &res) const {
  // alpha = 0.5 and beta = 1 is a stereographic projection, which sees a
  // pinhole camera with the same focal length around the optical axis
  VecX params = CameraModel::default_params(res);
  params(ALPHA) = 0.5;
  params(BETA) = 1.0;
  return params;
}

MatX EUCM::project_jacobian(const VecX &params, const Vec3 &p_C) const {
  assert(params.size() == NUM_PARAMS);
  const double alpha = params(ALPHA);
  const double beta = params(BETA);

  // Normalized point m = (x, y) / denom, denom = alpha * d + (1 - alpha) * z
  const double d = eucm_distance(beta, p_C);
  const double denom = alpha * d + (1.0 - alpha) * p_C.z();
  const Vec2 m{p_C.x() / denom, p_C.y() / denom};
  const Vec3 d_jac = Vec3{beta * p_C.x(), beta * p_C.y(), p_C.z()} / d;
  const Vec3 e_z{0.0, 0.0, 1.0};
  const Vec3 denom_jac = alpha * d_jac + (1.0 - alpha) * e_z;

  Mat<2, 3> J_m;
  J_m.row(0) = (Vec3{1.0, 0.0, 0.0} - m.x() * denom_jac).transpose() / denom;
  J_m.row(1) = (Vec3{0.0, 1.0, 0.0} - m.y() * denom_jac).transpose() / denom;

  const Vec2 focal{params(FX), params(FY)};
  MatX J = focal.asDiagonal() * J_m;
  return J;
}

MatX EUCM::params_jacobian(const VecX &params, const Vec3 &p_C) const {
  assert(params.size() == NUM_PARAMS);
  const double alpha = params(ALPHA);
  const double beta = params(BETA);

  const double d = eucm_distance(beta, p_C);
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

  // d m / d beta = -m * alpha * (d d / d beta) / denom, with
  // d d / d beta = (x^2 + y^2) / (2 * d)
  const double rho2 = p_C.x() * p_C.x() + p_C.y() * p_C.y();
  const Vec2 m_beta = -m * alpha * rho2 / (2.0 * d * denom);
  J.col(BETA) = focal.asDiagonal() * m_beta;

  return J;
}

void EUCM::back_project(const VecX &params, const Vec2 &x, Vec3 &ray) const {
  assert(params.size() == NUM_PARAMS);
  const double alpha = params(ALPHA);
  const double beta = params(BETA);

  // Normalized image point
  const double mx = (x.x() - params(CX)) / params(FX);
  const double my = (x.y() - params(CY)) / params(FY);
  const double r2 = mx * mx + my * my;

  // Lift to the ellipsoid, and then to a unit ray
  const double s = sqrt(std::max(0.0, 1.0 - (2.0 * alpha - 1.0) * beta * r2));
  const double mz = (1.0 - beta * alpha * alpha * r2) / (alpha * s + 1 - alpha);
  ray = Vec3{mx, my, mz}.normalized();
}

} // namespace cartesian
