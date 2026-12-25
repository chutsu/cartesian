#include "Mei5.hpp"

#include <algorithm>

#include "../core/LinearAlgebra.hpp"

#include "BrownConrady5.hpp"

namespace cartesian {

/** Parameter indices */
enum { FX = 0, FY, CX, CY, XI, K1, K2, K3, P1, P2, NUM_PARAMS };

/** Largest angle behind the image plane that can be projected */
static double mei_fov_parameter(const double xi) {
  return (xi <= 1.0) ? xi : 1.0 / xi;
}

std::string Mei5::type() const { return "Mei5"; }

int Mei5::project(const Vec2i &res,
                  const VecX &params,
                  const Vec3 &p_C,
                  Vec2 &z_hat) const {
  assert(params.size() == NUM_PARAMS);
  const double xi = params(XI);
  const VecX dist_params = params.tail(5);

  // Project to the unit sphere, and then to the normalized image plane
  const double d = p_C.norm();
  const double denom = p_C.z() + xi * d;
  if (p_C.z() <= -(mei_fov_parameter(xi) * d) || denom < 1e-12) {
    z_hat = Vec2{0.0, 0.0};
    return -1;
  }
  const Vec2 p{p_C.x() / denom, p_C.y() / denom};

  // Distort, scale and center
  const Vec2 p_d = radtan5_distort(dist_params, p);
  z_hat.x() = params(FX) * p_d.x() + params(CX);
  z_hat.y() = params(FY) * p_d.y() + params(CY);

  // Check projection is within image frame
  return in_image(res, z_hat) ? 0 : -1;
}

int Mei5::num_params() const { return 10; }

VecX Mei5::default_params(const Vec2i &res) const {
  // xi = 1 is a stereographic projection, which sees a pinhole camera with a
  // focal length of fx / (1 + xi) around the optical axis
  VecX params = CameraModel::default_params(res);
  const double xi = 1.0;
  params(0) *= 1.0 + xi;
  params(1) *= 1.0 + xi;
  params(XI) = xi;
  return params;
}

MatX Mei5::project_jacobian(const VecX &params, const Vec3 &p_C) const {
  assert(params.size() == NUM_PARAMS);
  const double xi = params(XI);
  const VecX dist_params = params.tail(5);

  // Normalized point p = (x, y) / denom, denom = z + xi * |p_C|
  const double d = p_C.norm();
  const double denom = p_C.z() + xi * d;
  const Vec2 p{p_C.x() / denom, p_C.y() / denom};
  const Vec3 denom_jac = Vec3{0.0, 0.0, 1.0} + xi * p_C / d;

  Mat<2, 3> J_p;
  J_p.row(0) = (Vec3{1.0, 0.0, 0.0} - p.x() * denom_jac).transpose() / denom;
  J_p.row(1) = (Vec3{0.0, 1.0, 0.0} - p.y() * denom_jac).transpose() / denom;

  const Mat2 J_dist = radtan5_point_jacobian(dist_params, p);
  const Vec2 focal{params(FX), params(FY)};

  MatX J = focal.asDiagonal() * J_dist * J_p;
  return J;
}

MatX Mei5::params_jacobian(const VecX &params, const Vec3 &p_C) const {
  assert(params.size() == NUM_PARAMS);
  const double xi = params(XI);
  const VecX dist_params = params.tail(5);

  const double d = p_C.norm();
  const double denom = p_C.z() + xi * d;
  const Vec2 p{p_C.x() / denom, p_C.y() / denom};
  const Vec2 p_d = radtan5_distort(dist_params, p);
  const Mat2 J_dist = radtan5_point_jacobian(dist_params, p);
  const Vec2 focal{params(FX), params(FY)};

  MatX J = zeros(2, NUM_PARAMS);
  J(0, FX) = p_d.x();
  J(1, FY) = p_d.y();
  J(0, CX) = 1.0;
  J(1, CY) = 1.0;

  // d p / d xi = -p * d / denom
  const Vec2 p_xi = -p * d / denom;
  J.col(XI) = focal.asDiagonal() * J_dist * p_xi;

  // Distortion parameters
  const MatX J_dist_params = radtan5_params_jacobian(p);
  J.block(0, K1, 2, 5) = focal.asDiagonal() * J_dist_params;

  return J;
}

void Mei5::back_project(const VecX &params, const Vec2 &x, Vec3 &ray) const {
  assert(params.size() == NUM_PARAMS);
  const double xi = params(XI);
  const VecX dist_params = params.tail(5);

  // Undistort to the normalized image plane
  const double px = (x.x() - params(CX)) / params(FX);
  const double py = (x.y() - params(CY)) / params(FY);
  const Vec2 p_d{px, py};
  const Vec2 p = radtan5_undistort(dist_params, p_d);

  // Lift to the unit sphere
  const double r2 = p.squaredNorm();
  const double s = sqrt(std::max(0.0, 1.0 + (1.0 - xi * xi) * r2));
  const double lambda = (xi + s) / (r2 + 1.0);
  ray = Vec3{lambda * p.x(), lambda * p.y(), lambda - xi};
}

} // namespace cartesian
