#pragma once

#include <string>

#include "../core/DataType.hpp"

namespace cartesian {

/**
 * Lissajous trajectory of a camera in front of a calibration target, e.g. a
 * figure of eight, at the distance `R` [m] in front of the target, of period
 * `T` [s], to simulate a camera-IMU calibration.
 *
 *     const LissajousTrajectory traj{"fig8-horiz", 0, T_WT, T_TO, w, h, R, T};
 *     const Mat4 T_WS = traj.get_pose(ts);
 *     const Vec3 a_WS = traj.get_acceleration(ts);
 */
struct LissajousTrajectory {
  const std::string traj_type = "figure8"; // Type, e.g. "fig8-horiz", "s-vert"
  const timestamp_t ts_start;              // Start timestamp
  const Mat4 T_WT;                         // Target pose
  const Mat4 T_TO;                         // Calibration origin
  const double calib_width;                // Calibration width
  const double calib_height;               // Calibration height
  const double R;               // Distance in-front of calibration target
  const double T;               // Period - Time it takes to complete [secs]
  const Vec3 g{0.0, 0.0, 9.81}; // Gravity vector

  double A;     // Amplitude in x-axis
  double B;     // Amplitude in y-axis
  double a;     // Angular velocity in x-axis
  double b;     // Angular velocity in y-axis
  double delta; // Phase offset

  double f; // Frequency
  double w; // Angular velocity

  double yaw_scale;   // Yaw scale
  double pitch_scale; // Pitch scale

  double pitch_bound; // Pitch bound [rad]
  double yaw_bound;   // Yaw bound [rad]

  /** Constructor, a trajectory of period `T_` in front of the target */
  LissajousTrajectory(const std::string &traj_type_,
                      const timestamp_t ts_start_,
                      const Mat4 &T_WT_,
                      const Mat4 &T_TO_,
                      const double calib_width_,
                      const double calib_height_,
                      const double R_,
                      const double T_);

  /** Get the orientation of the sensor in the calib origin frame at `ts_k` */
  Quat get_q_OS(const timestamp_t ts_k) const;

  /** Get the time derivative of the orientation `q_OS` at `ts_k` */
  Quat get_q_OS_dot(const timestamp_t ts_k) const;

  /** Get the pose of the sensor in the world frame at `ts_k` */
  Mat4 get_pose(const timestamp_t ts_k) const;

  /** Get the velocity of the sensor in the world frame at `ts_k` [m/s] */
  Vec3 get_velocity(const timestamp_t ts_k) const;

  /** Get the acceleration of the sensor in the world frame at `ts_k` [m/s^2] */
  Vec3 get_acceleration(const timestamp_t ts_k) const;

  /** Get the angular velocity of the sensor in the world frame at `ts_k` */
  Vec3 get_angular_velocity(const timestamp_t ts_k) const;

  /** Save the trajectory as csv to `save_path`, returns 0 on success */
  int save(const std::string &save_path) const;
};

} // namespace cartesian
