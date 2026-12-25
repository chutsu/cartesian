#pragma once

#include <ceres/ceres.h>

namespace cartesian {

/**
 * The Ceres manifold of the poses, x y z qx qy qz qw, with a 6D tangent space.
 *
 *     PoseManifold pose_plus; // Keep it alive with the problem
 *     problem.AddParameterBlock(pose.data(), 7);
 *     problem.SetManifold(pose.data(), &pose_plus);
 */
struct PoseManifold : ceres::Manifold {

  /** Plus, `ParamBlock::plus` of a pose */
  virtual bool Plus(const double *x,
                    const double *delta,
                    double *x_plus_delta) const;

  /**
   * Plus Jacobian, 7x6: [I6; 0]. This is not the derivative of the quaternion,
   * it goes with `CeresFactor`, which pads the minimal jacobian of a factor
   * with a zero column, so that jacobian * PlusJacobian is the minimal one.
   */
  virtual bool PlusJacobian(const double *x, double *jacobian) const;

  /** Minus, y - x in the tangent space, `ParamBlock::minus` of a pose */
  virtual bool Minus(const double *y, const double *x, double *y_minus_x) const;

  /** Minus Jacobian, 6x7: [I6 0], the left inverse of `PlusJacobian` */
  virtual bool MinusJacobian(const double *x, double *jacobian) const;

  /** Return Ambient size */
  virtual int AmbientSize() const;

  /** Return Tangent size */
  virtual int TangentSize() const;
};

} // namespace cartesian
