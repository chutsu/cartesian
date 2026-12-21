#include "TiltManifold.hpp"

#include "../core/DataType.hpp"
#include "../core/Macros.hpp"
#include "../core/Transform.hpp"
#include "../factors/ParamBlock.hpp"

namespace cartesian {

bool TiltManifold::Plus(const double *x,
                        const double *delta,
                        double *x_plus_delta) const {
  ParamBlock::plus(ParamBlock::POSE_TILT, x, delta, x_plus_delta);
  return true;
}

bool TiltManifold::PlusJacobian(const double *x, double *jacobian) const {
  // World-frame tilt [d0, d1, 0] expressed as a local-frame rotation:
  // dalpha_local = C_WT^T * [d0, d1, 0]
  Eigen::Map<Eigen::Matrix<double, 7, 2, Eigen::RowMajor>> J(jacobian);
  const Mat3 C = tf_rot(tf(x));
  J.setZero();
  J.block<3, 2>(3, 0) = C.transpose().leftCols<2>();
  return true;
}

bool TiltManifold::Minus(const double *y,
                         const double *x,
                         double *y_minus_x) const {
  ParamBlock::minus(ParamBlock::POSE_TILT, y, x, y_minus_x);
  return true;
}

bool TiltManifold::MinusJacobian(const double *x, double *jacobian) const {
  UNUSED(x);
  UNUSED(jacobian);
  return false;
}

int TiltManifold::AmbientSize() const { return 7; }

int TiltManifold::TangentSize() const { return 2; }

} // namespace cartesian
