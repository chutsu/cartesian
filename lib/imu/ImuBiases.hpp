#pragma once

#include "../core/DataType.hpp"

namespace cartesian {

/**
 * Imu biases
 *
 * The accelerometer and gyroscope biases, two parameter blocks of type
 * `ParamBlock::BIAS_ACC` and `ParamBlock::BIAS_GYR`.
 *
 *     ImuBiases biases;                     // Zero by default
 *     biases.bias_acc = Vec3{0.1, 0.0, -0.05}; // [m/s^2]
 *     biases.bias_gyr = Vec3{0.0, 0.01, 0.0};  // [rad/s]
 */
struct ImuBiases {
  Vec3 bias_acc = Vec3::Zero(); // Accelerometer bias [m/s^2]
  Vec3 bias_gyr = Vec3::Zero(); // Gyroscope bias [rad/s]
};

} // namespace cartesian
