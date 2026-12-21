#include "PoseManifold.hpp"

#include "../core/Macros.hpp"
#include "../factors/ParamBlock.hpp"

namespace cartesian {

bool PoseManifold::Plus(const double *x,
                        const double *delta,
                        double *x_plus_delta) const {
  ParamBlock::plus(ParamBlock::POSE, x, delta, x_plus_delta);
  return true;
}

bool PoseManifold::PlusJacobian(const double *x, double *jacobian) const {
  // See the header, the jacobians of the factors are padded with a zero column
  Eigen::Map<Eigen::Matrix<double, 7, 6, Eigen::RowMajor>> J(jacobian);
  UNUSED(x);
  J.topRows<6>().setIdentity();
  J.bottomRows<1>().setZero();
  return true;
}

bool PoseManifold::Minus(const double *y,
                         const double *x,
                         double *y_minus_x) const {
  ParamBlock::minus(ParamBlock::POSE, y, x, y_minus_x);
  return true;
}

bool PoseManifold::MinusJacobian(const double *x, double *jacobian) const {
  Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>> J(jacobian);
  UNUSED(x);
  J.leftCols<6>().setIdentity();
  J.rightCols<1>().setZero();
  return true;
}

int PoseManifold::AmbientSize() const { return 7; }

int PoseManifold::TangentSize() const { return 6; }

} // namespace cartesian
