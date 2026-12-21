#pragma once
#include "../core/DataType.hpp"

namespace cartesian {

/**
 * Imu biases
 *
 * The accelerometer and gyroscope biases, stored contiguously as [acc, gyr] so
 * that `data()` is a parameter block of type `ParamBlock::IMU_BIASES`.
 */
struct ImuBiases {
  Vec6 biases = Vec6::Zero();

  /** Zero biases */
  ImuBiases() = default;

  /** Constructor, `acc` is the accelerometer and `gyr` the gyroscope bias */
  ImuBiases(const Vec3 &acc, const Vec3 &gyr);

  /** Accelerometer bias [m/s^2] */
  Eigen::VectorBlock<Vec6, 3> acc();
  Eigen::VectorBlock<const Vec6, 3> acc() const;

  /** Gyroscope bias [rad/s] */
  Eigen::VectorBlock<Vec6, 3> gyr();
  Eigen::VectorBlock<const Vec6, 3> gyr() const;

  /** Pointer to the 6 values [acc, gyr], the parameter block */
  double *data();
  const double *data() const;
};

} // namespace cartesian
