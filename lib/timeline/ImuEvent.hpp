#pragma once

#include "../core/DataType.hpp"
#include "../core/LinearAlgebra.hpp"

#include "TimelineEvent.hpp"

namespace cartesian {

/**
 * An IMU measurement at a timestamp, added with `Timeline::add(ts, acc, gyr)`:
 * the accelerometer measurement `acc` [m/s^2], with gravity, and the gyroscope
 * measurement `gyr` [rad/s], both in the frame of the IMU, as measured, with
 * their biases and noise.
 *
 *     timeline.add(ts, acc, gyr);
 *
 *     if (auto imu = dynamic_cast<ImuEvent *>(event)) {
 *       imu_buffer.add(imu->ts, imu->acc, imu->gyr);
 *     }
 */
struct ImuEvent : TimelineEvent {
  Vec3 acc = zeros(3, 1); ///< Accelerometer measurement [m/s^2]
  Vec3 gyr = zeros(3, 1); ///< Gyroscope measurement [rad/s]

  ImuEvent(const timestamp_t ts_, const Vec3 &acc_, const Vec3 &gyr_);
};

} // namespace cartesian
