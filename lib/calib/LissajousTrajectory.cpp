#include "LissajousTrajectory.hpp"

#include <fstream>

#include "../core/Algebra.hpp"
#include "../core/Macros.hpp"
#include "../core/Time.hpp"
#include "../core/Transform.hpp"

namespace cartesian {

/**
 * The attitude of the sensor in the calib origin frame `t` [s] after the
 * start of `traj`: the angles `x` and `y` of its rotations about the x and
 * y axes, of `euler321(x, y, 0)`, and their rates [rad/s]. Both follow
 * k = sin^2(w t / 4), from 0 to 1 and back over the period.
 */
struct Attitude {
  double x;
  double y;
  double x_dot;
  double y_dot;
};

static Attitude attitude(const LissajousTrajectory &traj, const double t) {
  const double w = traj.w;
  const double k = pow(sin(0.25 * w * t), 2);
  const double k_dot = 0.25 * w * sin(0.5 * w * t);
  const double fx = 2.0 * M_PI * traj.pitch_scale;
  const double fy = 2.0 * M_PI * traj.yaw_scale;

  Attitude att;
  att.x = M_PI + traj.pitch_bound * sin(fx * k);
  att.y = traj.yaw_bound * sin(fy * k);
  att.x_dot = traj.pitch_bound * fx * cos(fx * k) * k_dot;
  att.y_dot = traj.yaw_bound * fy * cos(fy * k) * k_dot;
  return att;
}

/**
 * The position of the sensor in the calib origin frame `t` [s] after the
 * start of `traj`, its velocity and acceleration: x = A sin(a k + delta) and
 * y = B sin(b k) across the target, of k = sin^2(w t / 4), and z on the
 * sphere of radius R about the origin.
 */
struct Motion {
  Vec3 r;
  Vec3 v;
  Vec3 a;
};

static Motion motion(const LissajousTrajectory &traj, const double t) {
  // k and its derivatives
  const double w = traj.w;
  const double k = pow(sin(0.25 * w * t), 2);
  const double k_dot = 0.25 * w * sin(0.5 * w * t);
  const double k_ddot = 0.125 * w * w * cos(0.5 * w * t);

  // Across the target
  const double A = traj.A;
  const double B = traj.B;
  const double a = traj.a;
  const double b = traj.b;
  const double sx = sin(a * k + traj.delta);
  const double cx = cos(a * k + traj.delta);
  const double sy = sin(b * k);
  const double cy = cos(b * k);
  const double x = A * sx;
  const double y = B * sy;
  const double vx = A * a * cx * k_dot;
  const double vy = B * b * cy * k_dot;
  const double ax = A * a * (cx * k_ddot - a * sx * k_dot * k_dot);
  const double ay = B * b * (cy * k_ddot - b * sy * k_dot * k_dot);

  // On the sphere, z^2 = R^2 - x^2 - y^2, differentiated twice
  const double z = sqrt(traj.R * traj.R - x * x - y * y);
  const double vz = -(x * vx + y * vy) / z;
  const double v2 = vx * vx + vy * vy + vz * vz;
  const double az = -(v2 + x * ax + y * ay) / z;

  return Motion{Vec3{x, y, z}, Vec3{vx, vy, vz}, Vec3{ax, ay, az}};
}

LissajousTrajectory::LissajousTrajectory(const std::string &traj_type_,
                                         const timestamp_t ts_start_,
                                         const Mat4 &T_WT_,
                                         const Mat4 &T_TO_,
                                         const double calib_width_,
                                         const double calib_height_,
                                         const double R_,
                                         const double T_)
    : traj_type{traj_type_}, ts_start{ts_start_}, T_WT{T_WT_}, T_TO{T_TO_},
      calib_width{calib_width_},
      calib_height{calib_height_}, R{R_}, T{T_}, f{1.0 / T}, w{2.0 * M_PI * f} {
  // Trajectory type
  if (traj_type == "fig8-horiz") {
    a = 2.0 * M_PI * 1.0;
    b = 2.0 * M_PI * 2.0;
    delta = M_PI;
    A = calib_width * 0.3;
    B = calib_height * 0.3;
    yaw_scale = 1.0;
    pitch_scale = 2.0;
    yaw_bound = -atan2(A, R);
    pitch_bound = -atan2(B, R);

  } else if (traj_type == "fig8-vert") {
    a = 2.0 * M_PI * 2.0;
    b = 2.0 * M_PI * 1.0;
    delta = M_PI;
    A = calib_width * 0.3;
    B = calib_height * 0.3;
    yaw_scale = 2.0;
    pitch_scale = 1.0;
    yaw_bound = -atan2(A, R);
    pitch_bound = -atan2(B, R);

  } else if (traj_type == "s-horiz") {
    a = 2.0 * M_PI * 1.0;
    b = 2.0 * M_PI * 3.0;
    delta = M_PI;
    A = calib_width * 0.5;
    B = calib_height * 0.5;
    yaw_scale = 1.0;
    pitch_scale = 0.0;
    yaw_bound = -atan2(A, R);
    pitch_bound = -atan2(B, R);

  } else if (traj_type == "s-vert") {
    a = 2.0 * M_PI * 3.0;
    b = 2.0 * M_PI * 1.0;
    delta = M_PI;
    A = calib_width * 0.55;
    B = calib_height * 0.55;
    yaw_scale = 0.0;
    pitch_scale = 1.0;
    yaw_bound = -atan2(A, R);
    pitch_bound = -atan2(B, R);

  } else if (traj_type == "pan-vert") {
    a = 2.0 * M_PI * 0.0;
    b = 2.0 * M_PI * 1.0;
    delta = 0.0;
    A = calib_width * 0.95;
    B = calib_height * 0.95;
    yaw_scale = 1.0;
    pitch_scale = 1.0;
    yaw_bound = 0.0;
    pitch_bound = -atan2(B, R);

  } else if (traj_type == "pan-horiz") {
    a = 2.0 * M_PI * 1.0;
    b = 2.0 * M_PI * 0.0;
    delta = 0.0;
    A = calib_width * 0.95;
    B = calib_height * 0.95;
    yaw_scale = 1.0;
    pitch_scale = 1.0;
    yaw_bound = atan2(A, R);
    pitch_bound = 0.0;

  } else if (traj_type == "diag0") {
    a = 2.0 * M_PI * 1.0;
    b = 2.0 * M_PI * 1.0;
    delta = 0.0;
    A = calib_width * 0.6;
    B = calib_height * 0.6;
    yaw_scale = 1.0;
    pitch_scale = 1.0;
    yaw_bound = atan2(A, R);
    pitch_bound = -atan2(B, R);

  } else if (traj_type == "diag1") {
    a = 2.0 * M_PI * 1.0;
    b = 2.0 * M_PI * 1.0;
    delta = M_PI;
    A = calib_width * 0.6;
    B = calib_height * 0.6;
    yaw_scale = 1.0;
    pitch_scale = 1.0;
    yaw_bound = -atan2(A, R);
    pitch_bound = -atan2(B, R);

  } else {
    FATAL("Implementation Error!");
  }
}

Quat LissajousTrajectory::get_q_OS(const timestamp_t ts_k) const {
  const double t = ts2sec(ts_k) - ts2sec(ts_start);
  if (t < 0.0 || t > T) {
    FATAL("Implementation Error!");
  }

  // The quaternion of euler321(x, y, 0), of the half angles
  const Attitude att = attitude(*this, t);
  const double cx = cos(att.x / 2.0);
  const double sx = sin(att.x / 2.0);
  const double cy = cos(att.y / 2.0);
  const double sy = sin(att.y / 2.0);
  return Quat{cy * cx, cy * sx, sy * cx, -sy * sx};
}

Quat LissajousTrajectory::get_q_OS_dot(const timestamp_t ts_k) const {
  const double t = ts2sec(ts_k) - ts2sec(ts_start);
  if (t < 0.0 || t > T) {
    FATAL("Implementation Error!");
  }

  // The derivative of the quaternion of `get_q_OS` by the chain rule, of
  // the half angles and their rates
  const Attitude att = attitude(*this, t);
  const double cx = cos(att.x / 2.0);
  const double sx = sin(att.x / 2.0);
  const double cy = cos(att.y / 2.0);
  const double sy = sin(att.y / 2.0);
  const double dx = att.x_dot / 2.0;
  const double dy = att.y_dot / 2.0;
  const double qw_dot = -sy * cx * dy - cy * sx * dx;
  const double qx_dot = -sy * sx * dy + cy * cx * dx;
  const double qy_dot = cy * cx * dy - sy * sx * dx;
  const double qz_dot = -cy * sx * dy - sy * cx * dx;
  return Quat{qw_dot, qx_dot, qy_dot, qz_dot};
}

Mat4 LissajousTrajectory::get_pose(const timestamp_t ts_k) const {
  const double t = ts2sec(ts_k) - ts2sec(ts_start);
  if (t < 0.0 || t > T) {
    FATAL("Implementation Error!");
  }

  // The pose in the calib origin frame, in the world frame
  const Attitude att = attitude(*this, t);
  const Mat3 C_OS = euler321(Vec3{att.x, att.y, 0.0});
  const Vec3 r_OS = motion(*this, t).r;
  return T_WT * T_TO * tf(C_OS, r_OS);
}

Vec3 LissajousTrajectory::get_velocity(const timestamp_t ts_k) const {
  const double t = ts2sec(ts_k) - ts2sec(ts_start);
  if (t < 0.0 || t > T) {
    FATAL("Implementation Error!");
  }

  // The velocity in the calib origin frame, in the world frame
  const Mat3 C_WO = tf_rot(T_WT * T_TO);
  return C_WO * motion(*this, t).v;
}

Vec3 LissajousTrajectory::get_acceleration(const timestamp_t ts_k) const {
  const double t = ts2sec(ts_k) - ts2sec(ts_start);
  if (t < 0.0 || t > T) {
    FATAL("Implementation Error!");
  }

  // The acceleration in the calib origin frame, in the world frame
  const Mat3 C_WO = tf_rot(T_WT * T_TO);
  return C_WO * motion(*this, t).a;
}

Vec3 LissajousTrajectory::get_angular_velocity(const timestamp_t ts_k) const {
  const double t = ts2sec(ts_k) - ts2sec(ts_start);
  if (t < 0.0 || t > T) {
    FATAL("Implementation Error!");
  }

  // Angular velocity
  const Quat q_OS = get_q_OS(ts_k);
  const Quat q_OS_dot = get_q_OS_dot(ts_k);
  const Vec3 w_OS = 2.0 * (q_OS_dot * q_OS.inverse()).vec();

  // Transform velocity from calib origin frame (O) to world frame (W)
  const Mat4 T_WO = T_WT * T_TO;
  const Mat3 C_WO = tf_rot(T_WO);
  const Vec3 w_WS = C_WO * w_OS;

  return w_WS;
}

int LissajousTrajectory::save(const std::string &save_path) const {
  // Setup output file
  std::ofstream file{save_path};
  if (file.good() != true) {
    LOG_ERROR("Failed to open file for output!");
    return -1;
  }

  // File Header
  file << "#ts,";                                    // Timestamp
  file << "r_WS_W_x,r_WS_W_y,r_WS_W_z,";             // Position
  file << "q_WS_W_x,q_WS_W_y,q_WS_W_z,q_WS_W_w,";    // Rotation
  file << "v_WS_W_x,v_WS_W_y,v_WS_W_z,";             // Velocity
  file << "a_WS_S_x,a_WS_S_y,a_WS_S_z,";             // Acceleartion
  file << "w_WS_S_x,w_WS_S_y,w_WS_S_z" << std::endl; // Angular velocity

  // Output trajectory timestamps, positions and orientations as csv
  const timestamp_t ts_end = ts_start + sec2ts(T);
  const size_t num_positions = 1000;
  const auto timestamps = linspace(ts_start, ts_end, num_positions);

  for (const auto ts : timestamps) {
    // Sensor pose, velocity, acceleration and angular velocity
    const Mat4 T_WS_W = get_pose(ts);
    const Mat3 C_WS_W = tf_rot(T_WS_W);
    const Vec3 r_WS_W = tf_trans(T_WS_W);
    const Quat q_WS_W = tf_quat(T_WS_W);
    const Vec3 v_WS_W = get_velocity(ts);
    const Vec3 a_WS_W = get_acceleration(ts);
    const Vec3 w_WS_W = get_angular_velocity(ts);

    // Compute accelerometer and gyroscope measurement
    const Vec3 g_W{0.0, 0.0, 10.0}; // Gravity vector
    const Mat3 C_SW_W = C_WS_W.transpose();
    const Vec3 w_WS_S = C_SW_W * w_WS_W;
    const Vec3 a_WS_S = C_SW_W * (a_WS_W + g_W);

    // Timestamp
    file << ts << ",";
    // Position in world frame
    file << r_WS_W.x() << ",";
    file << r_WS_W.y() << ",";
    file << r_WS_W.z() << ",";
    // Rotation in world frame
    file << q_WS_W.x() << ",";
    file << q_WS_W.y() << ",";
    file << q_WS_W.z() << ",";
    file << q_WS_W.w() << ",";
    // Velocity in world frame
    file << v_WS_W.x() << ",";
    file << v_WS_W.y() << ",";
    file << v_WS_W.z() << ",";
    // Acceleartion in body frame
    file << a_WS_S.x() << ",";
    file << a_WS_S.y() << ",";
    file << a_WS_S.z() << ",";
    // Angular velocity in body frame
    file << w_WS_S.x() << ",";
    file << w_WS_S.y() << ",";
    file << w_WS_S.z() << std::endl;
  }

  // Close file
  file.close();
  return 0;
}

} // namespace cartesian
