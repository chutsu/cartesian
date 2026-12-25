#pragma once
#include "../core/DataType.hpp"

namespace cartesian {

struct ImuParams {
  int imu_id = 0;                 ///< IMU id
  double acc_noise_density = 0.0; ///< Accel noise density [m/s^2/sqrt(Hz)]
  double gyr_noise_density = 0.0; ///< Gyro noise density [rad/s/sqrt(Hz)]
  double bias_walk_acc = 0.0;     ///< Accel bias random walk [m/s^3/sqrt(Hz)]
  double bias_walk_gyr = 0.0;     ///< Gyro bias random walk [rad/s^2/sqrt(Hz)]
  Vec3 g{0.0, 0.0, 9.81};         ///< Gravity vector [m/s^2]
};

} // namespace cartesian
