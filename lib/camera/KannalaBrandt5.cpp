#include "KannalaBrandt5.hpp"

#include <algorithm>
#include <cmath>

#include "../core/LinearAlgebra.hpp"

namespace cartesian {

/** Parameter indices */
enum { FX = 0, FY, CX, CY, K1, NUM_PARAMS = 9 };

/** Evaluate th_d = th * (1 + k1 th^2 + ... + k5 th^10) and its derivative */
static void
equi5_theta(const VecX &k, const double th, double &thd, double &thd_th) {
  const double th2 = th * th;
  double poly = 1.0;   // 1 + k1 th^2 + ... + k5 th^10
  double poly_d = 1.0; // 1 + 3 k1 th^2 + ... + 11 k5 th^10
  double th_pow = 1.0;
  for (int i = 0; i < 5; i++) {
    th_pow *= th2;
    poly += k(i) * th_pow;
    poly_d += (2.0 * i + 3.0) * k(i) * th_pow;
  }
  thd = th * poly;
  thd_th = poly_d;
}

std::string KannalaBrandt5::type() const { return "KannalaBrandt5"; }

int KannalaBrandt5::project(const Vec2i &res,
                            const VecX &params,
                            const Vec3 &p_C,
                            Vec2 &z_hat) const {
  assert(params.size() == NUM_PARAMS);
  const VecX k = params.tail(5);
  const double x = p_C.x();
  const double y = p_C.y();
  const double z = p_C.z();
  const double r = sqrt(x * x + y * y);

  // Scale s such that the distorted point is s * (x, y), computed from the
  // angle off the optical axis so that rays 90 degrees or more are supported
  double s = 0.0;
  if (r < 1e-8) {
    if (z <= 0.0) {
      z_hat = Vec2{0.0, 0.0};
      return -1; // Ray along the negative optical axis
    }
    s = 1.0 / z;
  } else {
    double thd, thd_th;
    equi5_theta(k, atan2(r, z), thd, thd_th);
    s = thd / r;
  }

  z_hat.x() = params(FX) * s * x + params(CX);
  z_hat.y() = params(FY) * s * y + params(CY);

  // Check projection is within image frame
  return in_image(res, z_hat) ? 0 : -1;
}

int KannalaBrandt5::num_params() const { return 9; }

MatX KannalaBrandt5::project_jacobian(const VecX &params,
                                      const Vec3 &p_C) const {
  assert(params.size() == NUM_PARAMS);
  const VecX k = params.tail(5);
  const double x = p_C.x();
  const double y = p_C.y();
  const double z = p_C.z();
  const double r = sqrt(x * x + y * y);

  // Jacobian of the distorted point p_d = s * (x, y) w.r.t. p_C
  Mat<2, 3> J_pd = zeros(2, 3);
  if (r < 1e-8) {
    J_pd(0, 0) = 1.0 / z;
    J_pd(1, 1) = 1.0 / z;
    J_pd(0, 2) = -x / (z * z);
    J_pd(1, 2) = -y / (z * z);
  } else {
    double thd, thd_th;
    equi5_theta(k, atan2(r, z), thd, thd_th);
    const double s = thd / r;

    // th = atan2(r, z), r = |(x, y)|
    const double q = r * r + z * z;
    const Vec3 th_p{z * x / (r * q), z * y / (r * q), -r / q};
    const Vec3 r_p{x / r, y / r, 0.0};
    const Vec3 s_p = thd_th * th_p / r - thd / (r * r) * r_p;

    J_pd.block<1, 3>(0, 0) = x * s_p.transpose();
    J_pd.block<1, 3>(1, 0) = y * s_p.transpose();
    J_pd(0, 0) += s;
    J_pd(1, 1) += s;
  }

  const Vec2 focal{params(FX), params(FY)};
  MatX J = focal.asDiagonal() * J_pd;
  return J;
}

MatX KannalaBrandt5::params_jacobian(const VecX &params,
                                     const Vec3 &p_C) const {
  assert(params.size() == NUM_PARAMS);
  const VecX k = params.tail(5);
  const double x = p_C.x();
  const double y = p_C.y();
  const double z = p_C.z();
  const double r = sqrt(x * x + y * y);

  MatX J = zeros(2, NUM_PARAMS);
  J(0, CX) = 1.0;
  J(1, CY) = 1.0;
  if (r < 1e-8) {
    J(0, FX) = x / z;
    J(1, FY) = y / z;
    return J;
  }

  const double th = atan2(r, z);
  double thd, thd_th;
  equi5_theta(k, th, thd, thd_th);
  const double s = thd / r;
  J(0, FX) = s * x;
  J(1, FY) = s * y;

  // d th_d / d k_i = th^(2i + 3)
  double th_pow = th;
  for (int i = 0; i < 5; i++) {
    th_pow *= th * th;
    J(0, K1 + i) = params(FX) * x * th_pow / r;
    J(1, K1 + i) = params(FY) * y * th_pow / r;
  }

  return J;
}

void KannalaBrandt5::back_project(const VecX &params,
                                  const Vec2 &x,
                                  Vec3 &ray) const {
  assert(params.size() == NUM_PARAMS);
  const VecX k = params.tail(5);
  const double px = (x.x() - params(CX)) / params(FX);
  const double py = (x.y() - params(CY)) / params(FY);
  const Vec2 p_d{px, py};

  const double thd = p_d.norm();
  if (thd < 1e-12) {
    ray = Vec3{0.0, 0.0, 1.0};
    return;
  }

  // Invert th_d = th * (1 + k1 th^2 + ... + k5 th^10) with Newton's method
  double th = thd;
  for (int i = 0; i < 30; i++) {
    double f, df;
    equi5_theta(k, th, f, df);
    if (fabs(df) < 1e-12) {
      break;
    }
    const double step = (f - thd) / df;
    th -= step;
    if (fabs(step) < 1e-14) {
      break;
    }
  }

  // Unit ray, which can point 90 degrees or more off the optical axis
  const double scale = sin(th) / thd;
  ray = Vec3{scale * p_d.x(), scale * p_d.y(), cos(th)};
}

} // namespace cartesian
