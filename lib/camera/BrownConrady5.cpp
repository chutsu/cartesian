#include "BrownConrady5.hpp"

#include "../core/LinearAlgebra.hpp"

#include "Pinhole.hpp"

namespace cartesian {

/** Parameter indices */
enum { FX = 0, FY, CX, CY, K1, K2, K3, P1, P2, NUM_PARAMS };

/*******************************************************************************
 * RADIAL-TANGENTIAL DISTORTION
 ******************************************************************************/

Vec2 radtan5_distort(const VecX &dist_params, const Vec2 &p) {
  const double k1 = dist_params(0);
  const double k2 = dist_params(1);
  const double k3 = dist_params(2);
  const double p1 = dist_params(3);
  const double p2 = dist_params(4);

  // Radial distortion
  const double x = p.x();
  const double y = p.y();
  const double x2 = x * x;
  const double y2 = y * y;
  const double r2 = x2 + y2;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;
  const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;

  // Tangential distortion
  const double xy = x * y;
  const double dx = 2.0 * p1 * xy + p2 * (r2 + 2.0 * x2);
  const double dy = 2.0 * p2 * xy + p1 * (r2 + 2.0 * y2);

  return Vec2{x * radial + dx, y * radial + dy};
}

Vec2 radtan5_undistort(const VecX &dist_params, const Vec2 &p0) {
  // Gauss-Newton on p, such that radtan5_distort(p) = p0
  Vec2 p = p0;
  for (int i = 0; i < 20; i++) {
    const Vec2 err = p0 - radtan5_distort(dist_params, p);
    const Mat2 J = radtan5_point_jacobian(dist_params, p);
    p += J.inverse() * err;
    if (err.squaredNorm() < 1.0e-24) {
      break;
    }
  }
  return p;
}

Mat2 radtan5_point_jacobian(const VecX &dist_params, const Vec2 &p) {
  const double k1 = dist_params(0);
  const double k2 = dist_params(1);
  const double k3 = dist_params(2);
  const double p1 = dist_params(3);
  const double p2 = dist_params(4);

  const double x = p.x();
  const double y = p.y();
  const double r2 = x * x + y * y;
  const double r4 = r2 * r2;
  const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r2 * r4;

  // d radial / d r2
  const double radial_r2 = k1 + 2.0 * k2 * r2 + 3.0 * k3 * r4;

  Mat2 J;
  J(0, 0) = radial + 2.0 * x * x * radial_r2 + 2.0 * p1 * y + 6.0 * p2 * x;
  J(0, 1) = 2.0 * x * y * radial_r2 + 2.0 * p1 * x + 2.0 * p2 * y;
  J(1, 0) = J(0, 1);
  J(1, 1) = radial + 2.0 * y * y * radial_r2 + 6.0 * p1 * y + 2.0 * p2 * x;
  return J;
}

MatX radtan5_params_jacobian(const Vec2 &p) {
  const double x = p.x();
  const double y = p.y();
  const double xy = x * y;
  const double r2 = x * x + y * y;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;

  // Columns k1, k2, k3, p1, p2
  MatX J = zeros(2, 5);
  J.row(0) << x * r2, x * r4, x * r6, 2.0 * xy, r2 + 2.0 * x * x;
  J.row(1) << y * r2, y * r4, y * r6, r2 + 2.0 * y * y, 2.0 * xy;
  return J;
}

/*******************************************************************************
 * CAMERA MODEL
 ******************************************************************************/

std::string BrownConrady5::type() const { return "BrownConrady5"; }

int BrownConrady5::project(const Vec2i &res,
                           const VecX &params,
                           const Vec3 &p_C,
                           Vec2 &z_hat) const {
  assert(params.size() == NUM_PARAMS);
  const VecX dist_params = params.tail(5);

  // Project, distort and then scale and center
  const Vec2 p{p_C.x() / p_C.z(), p_C.y() / p_C.z()};
  const Vec2 p_d = radtan5_distort(dist_params, p);
  z_hat.x() = params(FX) * p_d.x() + params(CX);
  z_hat.y() = params(FY) * p_d.y() + params(CY);

  // Check projection is in front of the camera and within image frame
  const bool in_front = (p_C.z() > 0.0);
  return (in_front && in_image(res, z_hat)) ? 0 : -1;
}

int BrownConrady5::num_params() const { return 9; }

MatX BrownConrady5::project_jacobian(const VecX &params,
                                     const Vec3 &p_C) const {
  assert(params.size() == NUM_PARAMS);
  const Vec4 proj_params = params.head(4);
  const VecX dist_params = params.tail(5);
  const Vec2 p{p_C.x() / p_C.z(), p_C.y() / p_C.z()};

  const Mat2 J_k = pinhole_point_jacobian(proj_params);
  const Mat2 J_d = radtan5_point_jacobian(dist_params, p);
  const MatX J_p = pinhole_project_jacobian(p_C);
  MatX J = J_k * J_d * J_p;
  return J;
}

MatX BrownConrady5::params_jacobian(const VecX &params, const Vec3 &p_C) const {
  assert(params.size() == NUM_PARAMS);
  const Vec4 proj_params = params.head(4);
  const VecX dist_params = params.tail(5);
  const Vec2 p{p_C.x() / p_C.z(), p_C.y() / p_C.z()};
  const Vec2 p_d = radtan5_distort(dist_params, p);

  MatX J = zeros(2, NUM_PARAMS);
  J.block(0, 0, 2, 4) = pinhole_params_jacobian(p_d);
  const MatX J_k = pinhole_point_jacobian(proj_params);
  J.block(0, K1, 2, 5) = J_k * radtan5_params_jacobian(p);
  return J;
}

void BrownConrady5::back_project(const VecX &params,
                                 const Vec2 &x,
                                 Vec3 &ray) const {
  assert(params.size() == NUM_PARAMS);
  const double px = (x.x() - params(CX)) / params(FX);
  const double py = (x.y() - params(CY)) / params(FY);
  const Vec2 p = radtan5_undistort(params.tail(5), Vec2{px, py});
  ray = Vec3{p.x(), p.y(), 1.0}.normalized();
}

} // namespace cartesian
