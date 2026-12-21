#pragma once
#include "../core/DataType.hpp"

namespace cartesian {

/**
 * Imu biases
 *
 * The accelerometer and gyroscope biases, two parameter blocks of type
 * `ParamBlock::BIAS_ACC` and `ParamBlock::BIAS_GYR`.
 */
struct ImuBiases {
  Vec3 bias_acc = Vec3::Zero(); // Accelerometer bias [m/s^2]
  Vec3 bias_gyr = Vec3::Zero(); // Gyroscope bias [rad/s]
};

} // namespace cartesian
