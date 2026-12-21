#pragma once
#include "core/DataType.hpp"
#include "factors/Factor.hpp"

namespace cartesian {

/** Residual `A * v - b` of a velocity, its jacobian is `A` */
class AffineFactor : public Factor {
private:
  Eigen::Matrix<double, 2, 3> A_;
  Vec2 b_;

public:
  AffineFactor(double *v, const Eigen::Matrix<double, 2, 3> &A, const Vec2 &b)
      : Factor{"AffineFactor", {v}, {ParamBlock::VELOCITY}, 2}, A_{A}, b_{b} {}

  bool eval(double const *const *params,
            double *res,
            double **jacs = nullptr) const override {
    const Eigen::Map<const Vec3> v(params[0]);
    Eigen::Map<Vec2> r(res);
    r = A_ * v - b_;
    if (jacs != nullptr && jacs[0] != nullptr) {
      Eigen::Map<Eigen::Matrix<double, 2, 3, Eigen::RowMajor>> J(jacs[0]);
      J = A_;
    }
    return true;
  }
};

inline Eigen::Matrix<double, 2, 3> setup_A() {
  Eigen::Matrix<double, 2, 3> A;
  A << 1.0, 2.0, 3.0, -1.0, 0.5, 2.0;
  return A;
}

} // namespace cartesian
