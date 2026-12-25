#pragma once
#include "../core/DataType.hpp"

namespace cartesian {

/**
 * Interface of a simulated sensor trajectory: the pose and velocity of the
 * sensor at a time, and the accelerometer and gyroscope readings it gives, in
 * the sensor frame. `SimImu` simulates an IMU along a trajectory.
 *
 *     const SimCircle circle; // A SimTrajectory
 *     const Mat4 T_WS = circle.get_pose(1.0);
 *     const Vec3 acc = circle.get_body_acceleration(1.0, Vec3{0.0, 0.0, 9.81});
 */
struct SimTrajectory {
  virtual ~SimTrajectory() = default;

  /** Return trajectory duration [s] */
  virtual double get_duration() const = 0;

  /** Return sensor pose T_WS at time `time_s` */
  virtual Mat4 get_pose(const double time_s) const = 0;

  /** Return sensor velocity v_WS expressed in the world frame */
  virtual Vec3 get_velocity(const double time_s) const = 0;

  /** Return accelerometer reading (specific force) in the sensor frame */
  virtual Vec3 get_body_acceleration(const double time_s,
                                     const Vec3 &g) const = 0;

  /** Return gyroscope reading (angular velocity) in the sensor frame */
  virtual Vec3 get_body_angular_velocity(const double time_s) const = 0;
};

} // namespace cartesian
